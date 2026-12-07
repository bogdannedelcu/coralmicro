// MicroPython FreeRTOS task implementation
// Supports both fixed-script execution and interactive REPL over serial.
// Ctrl+C (0x03) interrupts running scripts via mp_sched_keyboard_interrupt().

#include "micropython_task.h"
#include "port/micropython_embed.h"
#include "mp_embed_safe.h"
#include "py/nlr.h"
#include "py/runtime.h"
#include "py/stackctrl.h"
#include "sentai_error.h"

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/timers.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "build_version.h"

extern bool sentai_is_recovery_mode(void);

// REPL activity tracking for watchdog (defined in sentai_runtime.cc)
extern void sentai_repl_activity(void);

// GC heap size for MicroPython.  Lives in .sdram_bss inside the
// 16 MB m_sdram region (0x81000000–0x81FFFFFF).  Build #730 map
// audit:
//   __sdram_bss_end__ = 0x81F31D14     ← top of used .sdram_bss
//   m_sdram top       = 0x82000000
//   slack             = 0x82000000 − 0x81F31D14 ≈ 846 KB
//
// This heap already accounts for 1 MB of .sdram_bss.  Bumping past
// **1.5 MB** overflows into the m_ncamera region — the linker will
// catch it at build time but it's worth documenting the ceiling.
// The 1 MB setting leaves ~846 KB of slack above sdram_bss end for
// future static buffers; reduce heap OR audit buffer growth before
// bumping further.
//
// History: 2026-04-21 increased 512 KB → 1 MB after E30 flow-trace
// hit MemoryError on a 13 KB "\\n".join() in save_csv; the heap
// was fragmented by pipeline + TPU + flow buffers + 461 sample
// strings, leaving no single block large enough for the CSV payload.
#define MP_GC_HEAP_SIZE (1024 * 1024)

// REPL line buffer size.
// 1024 chosen so the chunked uploader can pack ~192 raw bytes per
// `sentai.fs.append(path, b'...')` line: worst-case repr(bytes) = 4
// chars/byte → 192*4 + ~50 chars cmd overhead ≈ 818 chars.  Earlier
// 256-char limit forced 48-byte chunks and ~75 round-trips per file,
// which timed out the REPL prompt under USB CDC backpressure.
#define REPL_LINE_MAX 1024
// Multi-line block buffer size
#define REPL_BLOCK_MAX 4096

// Idle drain interval (ms) — REPL stdin polls at this granularity.
// Same value used in `sentai.rtos.sleep_ms` chunked path so async
// scheduler callbacks fire within ~10 ms regardless of the path.
#define MP_SCHED_DRAIN_MS 10

// Command history
#define HISTORY_SIZE 20
static char history[HISTORY_SIZE][REPL_LINE_MAX];
static int history_count = 0;   // total lines ever added
static int history_write = 0;   // next circular slot to write

static void history_add(const char* line) {
    if (line[0] == '\0') return;
    // Don't add duplicates of the last entry
    if (history_count > 0) {
        int last = (history_write + HISTORY_SIZE - 1) % HISTORY_SIZE;
        if (strcmp(history[last], line) == 0) return;
    }
    strncpy(history[history_write], line, REPL_LINE_MAX - 1);
    history[history_write][REPL_LINE_MAX - 1] = '\0';
    history_write = (history_write + 1) % HISTORY_SIZE;
    if (history_count < HISTORY_SIZE) history_count++;
}

// Get history entry by index (0 = most recent, 1 = one before, etc.)
static const char* history_get(int idx) {
    if (idx < 0 || idx >= history_count) return NULL;
    int pos = (history_write - 1 - idx + HISTORY_SIZE * 2) % HISTORY_SIZE;
    return history[pos];
}

// Console read/write - implemented in modsentai_hal.cc (C++ bridge)
extern int sentai_console_read(char* buf, int size);
extern void sentai_console_write(const char* buf, int size);

// ===================== Ctrl+C monitor =====================
// A small FreeRTOS task that polls serial for 0x03 (Ctrl+C) while a
// Python script is executing, and raises KeyboardInterrupt in the VM.

static volatile int ctrlc_monitor_running = 0;
static TaskHandle_t volatile ctrlc_monitor_handle = NULL;

extern void sentai_console_ctrlc_intercept(int on);
extern int  sentai_console_ctrlc_take(void);

// 2026-10-30 audit M1: this task used to READ one byte per 20 ms from the
// console stream and discard anything that was not 0x03 — during a paste it
// ate the first character of every following line, and a monitor left over
// from a quick Ctrl-C kept stealing bytes for the rest of the session.  It
// now only polls a flag that the USB RX path latches when it intercepts 0x03.
// C-02: never blindly call sentai_repl_activity() from here — doing so masked
// C-level deadlocks inside mp_repl.  Legitimate Python progress updates REPL
// activity directly from mp_repl (repl_readline / sleep_ms / repl_kick).
static void ctrlc_monitor_task(void* param) {
    (void)param;
    while (ctrlc_monitor_running) {
        if (sentai_console_ctrlc_take()) {
            mp_sched_keyboard_interrupt();
            // Small delay to avoid flooding interrupts
            vTaskDelay(pdMS_TO_TICKS(200));
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    ctrlc_monitor_handle = NULL;   // published before the task disappears
    vTaskDelete(NULL);
}

static void ctrlc_monitor_start(void) {
    sentai_console_ctrlc_intercept(1);
    if (ctrlc_monitor_handle != NULL) return;   // never run two monitors
    ctrlc_monitor_running = 1;
    TaskHandle_t handle = NULL;
    if (xTaskCreate(ctrlc_monitor_task, "ctrlc",
                    1024 / sizeof(StackType_t),
                    NULL, tskIDLE_PRIORITY + 2,
                    &handle) != pdPASS) {
        ctrlc_monitor_handle = NULL;
        ctrlc_monitor_running = 0;
    } else {
        ctrlc_monitor_handle = handle;
    }
}

static void ctrlc_monitor_stop(void) {
    ctrlc_monitor_running = 0;
    // Bounded join: the task sleeps at most 200 ms per iteration.
    for (int i = 0; i < 30 && ctrlc_monitor_handle != NULL; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    sentai_console_ctrlc_intercept(0);
}

// ===================== Safe boot: crash counter =====================
// Protects against boot loops caused by bad main.py.
// Before running main.py, writes a "pending" counter to /log/.boot_pending.
// If main.py completes (even with Python exception), the file is removed.
// If main.py causes a hard crash (C-level fault -> reboot), the file persists.
// After SAFE_MODE_MAX_ATTEMPTS consecutive hard crashes, main.py is skipped.

#define SAFE_MODE_MAX_ATTEMPTS 3
#define MAINPY_TIMEOUT_MS      30000  // 30s timeout for main.py
#define MAINPY_MAX_SIZE        (256 * 1024)  // 256 KB cap on /main.py (C-08)

// Forward declarations for FS functions
extern int sentai_fs_file_exists(const char* path);
extern int sentai_fs_size(const char* path);
extern int sentai_fs_read(const char* path, uint8_t* buf, int max_size);
extern int sentai_fs_write(const char* path, const uint8_t* buf, int size);
extern int sentai_fs_remove(const char* path);
extern int sentai_fs_makedirs(const char* path);
extern int sentai_fs_sync(void);
extern int sentai_usb_drive_get(void);

// Returns: 0 = run main.py, 1 = skip (safe mode)
// Side effect: increments and writes boot_pending counter
static int safe_boot_check(void) {
    int attempts = 0;

    if (sentai_fs_file_exists("/log/.boot_pending")) {
        int sz = sentai_fs_size("/log/.boot_pending");
        if (sz > 0 && sz <= 4) {
            uint8_t buf[4] = {0};
            sentai_fs_read("/log/.boot_pending", buf, sz);
            attempts = buf[0];
        }
        attempts++;
    }

    if (attempts >= SAFE_MODE_MAX_ATTEMPTS) {
        return 1;  // safe mode - skip main.py
    }

    // Write incremented counter and sync to microSD so an immediate hard
    // crash inside main.py leaves the pending marker on disk (SYS-C1).
    (void)sentai_fs_makedirs("/log");
    uint8_t counter = (uint8_t)attempts;
    if (sentai_fs_write("/log/.boot_pending", &counter, 1) != 1) {
        printf("[safe_boot] WARNING: cannot write /log/.boot_pending -- "
               "boot-loop protection inactive this boot\r\n");
    } else {
        (void)sentai_fs_sync();
    }

    return 0;
}

void sentai_safe_boot_clear(void) {
    if (!sentai_fs_file_exists("/log/.boot_pending")) {
        return;
    }
    if (sentai_fs_remove("/log/.boot_pending") != 0 &&
        sentai_fs_file_exists("/log/.boot_pending")) {
        printf("[safe_boot] WARNING: cannot clear /log/.boot_pending -- "
               "next boot counts as a failure\r\n");
    }
}

// ===================== Timeout timer for main.py =====================
static TimerHandle_t mainpy_timeout_timer = NULL;

static volatile int mainpy_timed_out = 0;
static void mainpy_timeout_callback(TimerHandle_t timer) {
    (void)timer;
    // Runs on the 720 B FreeRTOS timer task: no printf here (audit C1 —
    // printf -> _write needs >512 B of stack and takes RTOS locks).  Flag
    // it; the REPL task prints after the interrupted script returns.
    mainpy_timed_out = 1;
    mp_sched_keyboard_interrupt();
}

// ---- Supervised exec guard (shared by main.py and the radio $exec path) ----
// Ctrl-C monitor + one-shot deadline.  Re-entrant calls are refused so a
// nested guard cannot stop the outer one.
static volatile int exec_guard_depth = 0;
void sentai_mp_exec_guard_begin(int timeout_ms) {
    if (exec_guard_depth++ > 0) return;
    ctrlc_monitor_start();
    mainpy_timed_out = 0;
    if (timeout_ms > 0) {
        if (mainpy_timeout_timer == NULL) {
            mainpy_timeout_timer = xTimerCreate("mp_exec_to", pdMS_TO_TICKS(timeout_ms),
                                                pdFALSE, NULL, mainpy_timeout_callback);
        }
        if (mainpy_timeout_timer) {
            if (xTimerChangePeriod(mainpy_timeout_timer, pdMS_TO_TICKS(timeout_ms),
                                   pdMS_TO_TICKS(100)) != pdPASS) {
                SERR_LOG(SERR_MP_TIMER_FAIL, 1);
            }
            if (xTimerStart(mainpy_timeout_timer, pdMS_TO_TICKS(100)) != pdPASS) {
                SERR_LOG(SERR_MP_TIMER_FAIL, 2);
            }
        } else {
            printf("[mp] exec deadline timer unavailable -- running unbounded\r\n");
        }
    }
}
void sentai_mp_exec_guard_end(void) {
    if (exec_guard_depth == 0) return;
    if (--exec_guard_depth > 0) return;
    if (mainpy_timeout_timer &&
        xTimerStop(mainpy_timeout_timer, pdMS_TO_TICKS(100)) != pdPASS) {
        SERR_LOG(SERR_MP_TIMER_FAIL, 3);
    }
    ctrlc_monitor_stop();
    if (mainpy_timed_out) {
        mainpy_timed_out = 0;
        printf("\r\n[mp] exec TIMEOUT -- interrupted by deadline\r\n");
    }
}

// Execute main.py with Ctrl+C monitor AND timeout.
// Returns: 0 = success, -1 = exception/timeout/error
static int mp_exec_mainpy(const char* src, int timeout_ms) {
    sentai_mp_exec_guard_begin(timeout_ms);
    // Execute with safe error handling (returns -1 on exception)
    int rc = mp_embed_exec_str_safe(src);
    sentai_mp_exec_guard_end();
    return rc;
}

// Wrapper: execute a script string with Ctrl+C monitoring active
static void mp_exec_str_with_ctrlc(const char* src) {
    ctrlc_monitor_start();
    mp_embed_exec_str(src);
    ctrlc_monitor_stop();
}

// ---------- Helper: read one char from serial, blocking with yield ----------
// While idle, drain MicroPython's scheduler queue so callbacks scheduled
// from non-MP tasks (e.g. sentai_crazy_request_drain from crazy_rx_task)
// actually run instead of waiting until the user pastes Python bytecode.
// This mirrors the standard MicroPython port pattern where stdin polling
// is the natural place to call mp_handle_pending(true).
// One-byte pushback so repl_readline can peek past a '\r' for the '\n' of a
// CRLF pair without losing a byte that turned out to be something else.
static int repl_pushback = -1;
// Set when a line ended on a bare '\r' with nothing following within the
// peek window; a '\n' arriving as the first byte of the next line is then
// the rest of that CRLF pair, not an empty line.
static int repl_last_was_cr = 0;
// Max bytes discarded after an over-long line (bounded drain).
#define REPL_DRAIN_MAX (64 * 1024)

static int repl_getchar(void) {
    char ch;
    if (repl_pushback >= 0) {
        int c = repl_pushback;
        repl_pushback = -1;
        return c;
    }
    while (1) {
        int n = sentai_console_read(&ch, 1);
        if (n == 1) return (unsigned char)ch;
        /* `false`: drain scheduler callbacks but DON'T raise pending
         * exceptions. We're at REPL prompt with no NLR handler — a
         * raise here would propagate uncaught up `repl_readline` ->
         * `micropython_repl_task` and crash. Ctrl-C is handled
         * directly via `if (ch == 0x03)` in `repl_readline`. */
        mp_handle_pending(false);
        vTaskDelay(pdMS_TO_TICKS(MP_SCHED_DRAIN_MS));
    }
}

// ---------- Helper: read one char with timeout (ms). Returns -1 on timeout ----------
static int repl_getchar_timeout(int timeout_ms) {
    char ch;
    int waited = 0;
    if (repl_pushback >= 0) {
        int c = repl_pushback;
        repl_pushback = -1;
        return c;
    }
    while (waited < timeout_ms) {
        int n = sentai_console_read(&ch, 1);
        if (n == 1) return (unsigned char)ch;
        /* `false`: drain scheduler callbacks but DON'T raise pending
         * exceptions. We're at REPL prompt with no NLR handler — a
         * raise here would propagate uncaught up `repl_readline` ->
         * `micropython_repl_task` and crash. Ctrl-C is handled
         * directly via `if (ch == 0x03)` in `repl_readline`. */
        mp_handle_pending(false);
        vTaskDelay(pdMS_TO_TICKS(MP_SCHED_DRAIN_MS));
        waited += 10;
    }
    return -1;
}

// ---------- Helper: consume remaining bytes of an escape sequence ----------
// After reading ESC [ <ch3>, some sequences have more bytes (e.g. ESC[1;5C).
// Consume everything until a final letter (A-Z, a-z, ~) or timeout.
static void repl_consume_escape_tail(int ch3) {
    // If ch3 is already a final character (letter or ~), sequence is complete
    if ((ch3 >= 'A' && ch3 <= 'Z') || (ch3 >= 'a' && ch3 <= 'z') || ch3 == '~')
        return;
    // Bounded consume until final char, timeout, or 32-byte cap (Slice 4)
    for (int i = 0; i < 32; ++i) {
        int c = repl_getchar_timeout(50);
        if (c < 0) break;  // timeout - done
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '~')
            break;  // final char consumed
    }
}

// ---------- Helper: write string to serial ----------
static void repl_puts(const char* s) {
    sentai_console_write(s, strlen(s));
}

// ---------- Helper: clear current line on terminal and rewrite ----------
static void repl_replace_line(char* buf, int* pos, const char* new_line) {
    // Erase current line: move cursor back, overwrite with spaces, move back again
    while (*pos > 0) {
        repl_puts("\b \b");
        (*pos)--;
    }
    int new_len = strlen(new_line);
    if (new_len >= REPL_LINE_MAX) new_len = REPL_LINE_MAX - 1;
    memcpy(buf, new_line, new_len);
    buf[new_len] = '\0';
    *pos = new_len;
    sentai_console_write(buf, new_len);
}

// ---------- Helper: read a line with echo + backspace + history ----------
// Returns line length (without null terminator). Line does NOT include \n.
// Returns -1 on Ctrl+C.
static int repl_readline(char* buf, int max_len) {
    int pos = 0;
    int hist_idx = -1;  // -1 = not browsing history

    while (pos < max_len - 1) {
        int ch = repl_getchar();

        if (ch == '\n' && pos == 0 && repl_last_was_cr) {
            // Second half of a CRLF pair whose '\n' arrived after we had
            // already returned the line (USB packet boundary) -- not an
            // empty line.  State-based, so it does not depend on timing.
            repl_last_was_cr = 0;
            continue;
        }
        repl_last_was_cr = 0;
        if (ch == '\r' || ch == '\n') {
            if (ch == '\r') {
                // CRLF endings (pasted scripts, most terminals) arrive as
                // two bytes.  Swallow the '\n' here, otherwise it is read as
                // an empty line and terminates an indented block early.
                int nx = repl_getchar_timeout(5);
                if (nx >= 0 && nx != '\n') repl_pushback = nx;
                if (nx < 0) repl_last_was_cr = 1;   // '\n' may still follow
            }
            repl_puts("\r\n");
            break;
        }
        if (ch == 0x7F || ch == '\b') {
            // Backspace
            if (pos > 0) {
                pos--;
                repl_puts("\b \b");
            }
            continue;
        }
        if (ch == 0x03) {
            // Ctrl+C - cancel current input
            repl_puts("\r\nKeyboardInterrupt\r\n");
            buf[0] = '\0';
            return -1;
        }
        if (ch == 0x1B) {
            // Escape sequence - read with timeout to avoid blocking
            int ch2 = repl_getchar_timeout(100);
            if (ch2 < 0) {
                // Bare ESC pressed - ignore
                continue;
            }
            if (ch2 == '[' || ch2 == 'O') {
                int ch3 = repl_getchar_timeout(100);
                if (ch3 < 0) {
                    // Incomplete sequence - ignore
                    continue;
                }
                if (ch3 == 'A') {
                    // Up arrow - older history
                    if (hist_idx + 1 < history_count) {
                        hist_idx++;
                        const char* h = history_get(hist_idx);
                        if (h) repl_replace_line(buf, &pos, h);
                    }
                } else if (ch3 == 'B') {
                    // Down arrow - newer history
                    if (hist_idx > 0) {
                        hist_idx--;
                        const char* h = history_get(hist_idx);
                        if (h) repl_replace_line(buf, &pos, h);
                    } else if (hist_idx == 0) {
                        hist_idx = -1;
                        repl_replace_line(buf, &pos, "");
                    }
                } else {
                    // Other escape sequence (Left/Right/Home/End/Delete/F-keys etc.)
                    // Consume any remaining bytes to avoid garbage in input
                    repl_consume_escape_tail(ch3);
                }
            }
            // else: ESC followed by something unexpected - just ignore
            continue;
        }
        if (ch >= 0x20 && ch < 0x7F) {
            buf[pos++] = (char)ch;
            // Echo
            char echo = (char)ch;
            sentai_console_write(&echo, 1);
        }
    }
    buf[pos] = '\0';
    // Notify watchdog that REPL received input
    sentai_repl_activity();
    if (pos >= max_len - 1) {
        // Line overflowed the editor buffer.  Drain the rest of it (bounded)
        // so the tail is not executed as a second, truncated statement.
        int drained = 0;
        while (drained < REPL_DRAIN_MAX) {
            int c = repl_getchar_timeout(200);
            if (c < 0 || c == '\r' || c == '\n') break;
            drained++;
        }
        char msg[160];
        snprintf(msg, sizeof(msg),
                 "\r\n[repl] line too long (>%d chars, %d more discarded) -- "
                 "input cancelled; use sentai.fs + exec() for long code\r\n",
                 max_len - 1, drained);
        repl_puts(msg);
        buf[0] = '\0';
        // -1 = "cancel", same as Ctrl-C: inside a block this discards the
        // whole block instead of letting a 0 ("empty line") execute the
        // truncated part (§14 review).
        return -1;
    }
    return pos;
}

// ---------- Check if a line starts a multi-line block ----------
// Returns 1 if line ends with ':' (for, if, while, def, class, etc.)
static int is_block_start(const char* line) {
    int len = strlen(line);
    // Skip trailing whitespace
    while (len > 0 && (line[len-1] == ' ' || line[len-1] == '\t'))
        len--;
    return (len > 0 && line[len-1] == ':');
}

// ---------- Check if a line is blank (only whitespace) ----------
static int is_blank(const char* line) {
    while (*line) {
        if (*line != ' ' && *line != '\t') return 0;
        line++;
    }
    return 1;
}

// The fixed-script task (`micropython_start_task`) was removed 2026-10-31:
// it had no callers and its own `static char gc_heap[MP_GC_HEAP_SIZE]`
// kept a second 1 MB of .sdram_bss reserved for nothing (audit m1).  Two
// MicroPython instances cannot coexist anyway — the embed port has one
// global state.

// ===================== REPL task =====================

static void micropython_repl_task(void* param) {
    (void)param;

    static char gc_heap[MP_GC_HEAP_SIZE] __attribute__((section(".sdram_noinit")));  /* EXP-s279: gc_init() clears its own tables */
    int stack_top;

    printf("[MicroPython] REPL task started\r\n");
    mp_embed_init(&gc_heap[0], sizeof(gc_heap), &stack_top);
    // Python recursion must raise RecursionError, not overflow the 16 KB
    // FreeRTOS stack into a hardware reset (audit M3).  Leave 3 KB for the
    // C frames below the VM (console, FileX, lexer).
    mp_stack_set_limit(16384 - 3072);

    // Populate sys.path so 'import mymodule' finds /mymodule.py on LittleFS
    mp_obj_list_append(mp_sys_path, mp_obj_new_str("/", 1));
    mp_obj_list_append(mp_sys_path, mp_obj_new_str("/lib", 4));

    // Auto-import sentai so it's always available in the REPL and main.py
    // This also makes all sub-modules (sentai.io, sentai.fs, etc.) accessible.
    mp_embed_exec_str("import sentai");

    // ===================== Crazyflie radio bridge auto-init =====================
    // Bring the radio bridge up BEFORE main.py runs.  Rationale (NASA/JPL §M
    // anti-brick + §F escalation): radio is the ONLY remote-recovery path
    // for a board deployed on the drone (no USB cable in flight).  If we
    // depend on main.py to call `sentai.crazy.init()`, then any /main.py
    // corruption (lost on power-cycle, truncated upload, syntax error,
    // SAFE MODE skip after 3 boot loops) means the board goes radio-deaf
    // with no way to recover except plugging USB back in.
    //
    // Doing it here in firmware decouples self-healing from FAT/MicroPython
    // state.  Idempotent on the API side (`sentai_crazy_init` no-ops if
    // already running), so legacy main.py files that call it remain valid.
    //
    // UART2 / LPUART6 ownership: this claims the wire.  Dev workflows that
    // need REPL-on-UART or raw `sentai.uart.*` must call
    // `sentai.crazy.stop()` first.  Documented in agent.md §17.5/§18.
    //
    // Failure handling: if init returns negative (UART unavailable, drone
    // power off, hardware fault), we log the error code and continue —
    // USB-side REPL stays fully functional, only the radio surface is
    // missing.  Embeded.md §F: degraded mode > silent failure.
    extern int sentai_sleep_restore_pending(void);
    if (sentai_is_recovery_mode()) {
        printf("[boot] recovery mode: crazy bridge auto-init skipped\r\n");
    } else if (!sentai_usb_drive_get() && !sentai_sleep_restore_pending()) {
        extern int sentai_crazy_init(uint32_t baudrate);
        int crc = sentai_crazy_init(576000);  /* CF deck UART baud */
        if (crc == 0) {
            printf("[boot] crazy bridge auto-init OK (radio surface up)\r\n");
        } else {
            printf("[boot] crazy bridge auto-init failed: %d "
                   "(USB REPL still up; radio degraded)\r\n", crc);
        }
    } else if (sentai_sleep_restore_pending()) {
        printf("[boot] sleep wakeup: UART2 owner deferred to Wave-2 restore\r\n");
    } else {
        printf("[boot] storage mode: crazy bridge auto-init skipped\r\n");
    }

    // EXP-s279: the SD card mounts in its own task now (~1.6 s); /main.py lives on the card, so wait
    // for the mount (and Wave-2 sleep peripheral restore, if any) before looking for it.
    // In recovery mode g_sentai_fs_boot_done is already 1 so this returns immediately (SYS-C4).
    { extern int sentai_fs_boot_wait(uint32_t timeout_ms); (void)sentai_fs_boot_wait(25000u); }

    // OP-S10-W27: expose wakeup-restored peripheral summary as global SLEEP_RESTORED
    // in main.py / REPL namespace (also queryable via sentai.sys.sleep_restored()).
    mp_embed_exec_str("SLEEP_RESTORED = sentai.sys.sleep_restored()");

    // Auto-run /main.py if it exists on the user partition
    // Protected by safe boot counter + timeout to prevent boot loops.
    // (skip in recovery mode or if USB drive is active — SYS-C4)
    {
        if (sentai_is_recovery_mode()) {
            printf("[boot] recovery mode: /main.py skipped\r\n");
        } else if (!sentai_usb_drive_get() && sentai_fs_file_exists("/main.py")) {
            int skip = safe_boot_check();

            if (skip) {
                printf("\r\n");
                printf("*********************************************\r\n");
                printf("*  SAFE MODE - main.py skipped              *\r\n");
                printf("*  %d consecutive boot failures detected     *\r\n",
                       SAFE_MODE_MAX_ATTEMPTS);
                printf("*  Fix main.py, then run:                   *\r\n");
                printf("*    sentai.fs.remove('/log/.boot_pending')  *\r\n");
                printf("*  Or delete main.py:                       *\r\n");
                printf("*    sentai.fs.remove('/main.py')            *\r\n");
                printf("*********************************************\r\n");
            } else {
                int size = sentai_fs_size("/main.py");
                if (size > MAINPY_MAX_SIZE) {
                    printf("[main.py] ERROR: file too large (%d > %d bytes) -- skipped\r\n",
                           size, MAINPY_MAX_SIZE);
                } else if (size > 0) {
                    // C-08: allocate inside nlr_push so MemoryError never hits nlr_jump_fail.
                    nlr_buf_t nlr;
                    if (nlr_push(&nlr) == 0) {
                        uint8_t* buf = (uint8_t*)m_new(byte, (size_t)size + 1u);
                        int n = sentai_fs_read("/main.py", buf, size);

                        if (n > 0) {
                            buf[n] = '\0';
                            printf("\r\n[main.py] Running (%d bytes, timeout %ds)...\r\n",
                                   n, MAINPY_TIMEOUT_MS / 1000);
                            int rc = mp_exec_mainpy((const char*)buf, MAINPY_TIMEOUT_MS);
                            if (rc == 0) {
                                printf("[main.py] Finished OK.\r\n");
                            } else {
                                printf("[main.py] FAILED (errors above, also in /log/boot.log)\r\n");
                            }
                        }
                        m_del(byte, buf, (size_t)size + 1u);
                        nlr_pop();
                    } else {
                        printf("[main.py] ERROR: allocation failed (%d bytes)\r\n", size);
                    }
                }
                // We survived (even if /main.py was empty or unreadable) - clear boot counter.
                sentai_safe_boot_clear();
            }
        }
    }

    // Stop boot logging - REPL is about to start
    {
        extern void sentai_boot_log_stop(void);
        sentai_boot_log_stop();
        printf("[MicroPython] Boot log saved to /log/boot.log\r\n");
    }

    repl_puts("\r\n");
    {
        char banner[128];
        snprintf(banner, sizeof(banner),
            "MicroPython REPL on SentAI board v1.1  [build #%d  %s]\r\n",
            BUILD_VERSION, BUILD_TIMESTAMP);
        repl_puts(banner);
    }
    repl_puts("Ctrl+C to interrupt running code or cancel input.\r\n");
    repl_puts("\r\n");

    static char line[REPL_LINE_MAX];
    static char block[REPL_BLOCK_MAX];

    while (1) {
        repl_puts(">>> ");
        int len = repl_readline(line, sizeof(line));

        if (len <= 0) {
            // Empty line or Ctrl+C - do nothing, show new prompt
            continue;
        }

        // Check if this starts a multi-line block
        if (is_block_start(line)) {
            // Start accumulating a block
            int off = 0;
            int cancelled = 0;
            off += snprintf(block + off, sizeof(block) - off, "%s\n", line);

            while (off < (int)sizeof(block) - REPL_LINE_MAX) {
                repl_puts("... ");
                len = repl_readline(line, sizeof(line));

                if (len == -1) {
                    // Ctrl+C during block input - cancel block
                    cancelled = 1;
                    break;
                }

                if (len == 0 || is_blank(line)) {
                    // Empty line ends the block
                    break;
                }

                off += snprintf(block + off, sizeof(block) - off, "%s\n", line);
            }

            if (!cancelled) {
                block[off] = '\0';
                // Add first line of block to history
                char first_line[REPL_LINE_MAX];
                const char* nl = strchr(block, '\n');
                int flen = nl ? (int)(nl - block) : (int)strlen(block);
                if (flen >= REPL_LINE_MAX) flen = REPL_LINE_MAX - 1;
                memcpy(first_line, block, flen);
                first_line[flen] = '\0';
                history_add(first_line);
                mp_exec_str_with_ctrlc(block);
            }
        } else {
            // Single line - execute with Ctrl+C monitoring
            history_add(line);
            mp_exec_str_with_ctrlc(line);
        }
    }

    // Never reached, but for completeness:
    mp_embed_deinit();
    vTaskDelete(NULL);
}

void micropython_start_repl_task(unsigned int stack_size,
                                 unsigned int priority) {
    BaseType_t ret = xTaskCreate(
        micropython_repl_task, "mp_repl",
        stack_size / sizeof(StackType_t),
        NULL, priority, NULL);

    if (ret != pdPASS) {
        printf("[MicroPython] ERROR: Failed to create REPL task\r\n");
    } else {
        printf("[MicroPython] REPL task created (stack=%u, priority=%u)\r\n",
               stack_size, priority);
    }
}
