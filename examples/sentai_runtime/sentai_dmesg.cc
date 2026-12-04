// SentAI in-RAM dmesg ring buffer — implementation.
//
// Design choices:
//   * Static SDRAM buffer, no heap, no malloc, no FreeRTOS objects required
//     for storage (the FS object is not allocated dynamically).
//   * Lock-free single-byte ring index manipulation.  A short critical
//     section (taskENTER_CRITICAL_FROM_ISR / EXIT) guards the head/tail
//     update so the buffer is consistent under preemption and from ISR
//     context.  Critical section is bounded to a memcpy of at most a few
//     hundred bytes — well under any RTOS interrupt-latency budget.
//   * Power-of-two size so wrap-around is a cheap mask.
//   * Format is line-oriented: each entry is a single line ending with
//     '\n', so the output is directly readable on the REPL.
//   * Truncating overflow: when the ring is full the oldest bytes are
//     overwritten.  A 32-bit dropped counter records how many bytes were
//     thrown away — accessible from MicroPython for diagnostics.

#include "sentai_dmesg.h"

#include <stdio.h>
#include <string.h>

#ifndef SENTAI_PLATFORM_SIM
#include "libs/base/timer.h"
#endif
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"

// ---------------------------------------------------------------------------
// Storage — static, in SDRAM, zero-initialised in BSS.
// 16 KiB ≅ ~150 average-sized log lines, plenty for post-mortem of a single
// USB transaction or a recent crash window.
// ---------------------------------------------------------------------------
#define DMESG_BUF_SIZE   (16U * 1024U)
#define DMESG_BUF_MASK   (DMESG_BUF_SIZE - 1U)
static_assert((DMESG_BUF_SIZE & DMESG_BUF_MASK) == 0,
              "DMESG_BUF_SIZE must be a power of two");

#define DMESG_LINE_MAX   256U

static char     g_dmesg_buf[DMESG_BUF_SIZE] __attribute__((section(".sdram_bss")));
// Producer (write) index — strictly monotonic 32-bit, never reset on clear (DMG-H2).
static volatile uint32_t g_dmesg_head = 0;
// Clear generation counter — incremented by sentai_dmesg_clear() so sliced
// readers never splice pre-clear and post-clear data (DMG-H2).
static volatile uint32_t g_dmesg_gen = 0;
// Bytes currently held in the buffer (≤ DMESG_BUF_SIZE).
static volatile uint32_t g_dmesg_count = 0;
// Total bytes silently dropped by overwrite or ISR omission (informational).
static volatile uint32_t g_dmesg_dropped = 0;
// Count of formatted log calls dropped because they ran in ISR context (DMG-H1).
static volatile uint32_t g_dmesg_isr_dropped = 0;

// Millisecond-resolution monotonic uptime (DMG-H2).
// Uses GPT1 hardware microseconds on ARM (safe in task and ISR context,
// immune to SysTick under-counting during TPU invokes and 5 s watchdog steps).
static inline uint32_t dmesg_now_ms(void) {
#if defined(SENTAI_PLATFORM_SIM)
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
#else
    return (uint32_t)(coralmicro::TimerMicros() / 1000ULL);
#endif
}

const char *sentai_dmesg_basename(const char *path) {
    if (path == NULL) return "?";
    const char *p = path;
    const char *last = path;
    while (*p) {
        if (*p == '/' || *p == '\\') last = p + 1;
        p++;
    }
    return last;
}

// Append `n` raw bytes to the ring.  Must be called with the critical
// section already held by the caller.  Overwrites the oldest bytes if the
// ring is full.
static void dmesg_append_locked(const char *src, uint32_t n) {
    if (n == 0U) return;
    if (n > DMESG_BUF_SIZE) {
        // The single message is larger than the entire buffer: keep only
        // the trailing DMESG_BUF_SIZE bytes (preserve the recent end).
        src += (n - DMESG_BUF_SIZE);
        n   = DMESG_BUF_SIZE;
    }

    uint32_t head = g_dmesg_head & DMESG_BUF_MASK;
    uint32_t first = DMESG_BUF_SIZE - head;
    if (first > n) first = n;
    memcpy(&g_dmesg_buf[head], src, first);
    if (n > first) {
        memcpy(&g_dmesg_buf[0], src + first, n - first);
    }

    g_dmesg_head += n;
    uint32_t new_count = g_dmesg_count + n;
    if (new_count > DMESG_BUF_SIZE) {
        g_dmesg_dropped += (new_count - DMESG_BUF_SIZE);
        new_count = DMESG_BUF_SIZE;
    }
    g_dmesg_count = new_count;
}

// Task-context formatting path: kept noinline so `char line[256]` + vsnprintf
// stack frame is NEVER allocated on the 1 KiB MSP ISR stack (DMG-H1).
static __attribute__((noinline)) void sentai_dmesg_v_task(
    dmesg_level_t level, const char *fmt, va_list ap) {
    static const char level_chars[] = "DIWE";
    char line[DMESG_LINE_MAX];
    uint32_t ts = dmesg_now_ms();

    int hdr = snprintf(line, sizeof(line), "[%10lu] %c ",
                       (unsigned long)ts,
                       level_chars[level <= DMESG_ERROR ? (int)level : (int)DMESG_ERROR]);
    if (hdr < 0) hdr = 0;
    if ((unsigned)hdr >= sizeof(line)) hdr = (int)sizeof(line) - 1;

    int body = vsnprintf(line + hdr, sizeof(line) - (size_t)hdr, fmt, ap);
    if (body < 0) body = 0;

    int total = hdr + body;
    if ((unsigned)total >= sizeof(line) - 1) {
        total = (int)sizeof(line) - 2;  // leave room for '\n' and '\0'
    }
    line[total]     = '\n';
    line[total + 1] = '\0';
    uint32_t n = (uint32_t)total + 1U;  // include the newline

    UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    dmesg_append_locked(line, n);
    taskEXIT_CRITICAL_FROM_ISR(saved);
}

void sentai_dmesg_v(dmesg_level_t level, const char *fmt, va_list ap) {
#if !defined(SENTAI_PLATFORM_SIM)
    // Never run 256 B line buffer + vsnprintf on the 1 KiB MSP ISR stack (DMG-H1).
    if (xPortIsInsideInterrupt() != pdFALSE) {
        static const char kIsrDropMsg[] = "[ISR] dmesg dropped (use task context)\n";
        UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
        g_dmesg_isr_dropped++;
        g_dmesg_dropped++;
        if (g_dmesg_isr_dropped == 1U || (g_dmesg_isr_dropped & 63U) == 0U) {
            dmesg_append_locked(kIsrDropMsg, (uint32_t)(sizeof(kIsrDropMsg) - 1U));
        }
        taskEXIT_CRITICAL_FROM_ISR(saved);
        return;
    }
#endif
    sentai_dmesg_v_task(level, fmt, ap);
}

void sentai_dmesg(dmesg_level_t level, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    sentai_dmesg_v(level, fmt, ap);
    va_end(ap);
}

// Readers copy in DMESG_READ_CHUNK slices, each under its own short critical
// section, instead of holding interrupts off for a 16 KiB memcpy (audit
// 2026-10-30: the CSI ISR is timing-sensitive, a 16 KiB copy from SDRAM is
// ~tens of µs of masked interrupts).  Writers may lap the reader between
// slices; `g_dmesg_head` is monotonic, so the bytes at offset `off` from the
// snapshot tail are stale once more than (free space + off) bytes have been
// appended since the snapshot.  In that case the read stops early: the
// caller gets the slices copied so far (the OLDER part of the snapshot,
// each slice internally consistent) and misses the newest lines, which
// the next read will return.
#define DMESG_READ_CHUNK 256U

size_t sentai_dmesg_read(char *out, size_t out_size) {
    if (out == NULL || out_size == 0U) return 0U;

    UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    uint32_t count = g_dmesg_count;
    uint32_t head0 = g_dmesg_head;
    uint32_t gen0  = g_dmesg_gen;
    taskEXIT_CRITICAL_FROM_ISR(saved);

    uint32_t head = head0 & DMESG_BUF_MASK;
    // Tail = head - count (modulo buffer size).
    uint32_t tail  = (head + DMESG_BUF_SIZE - count) & DMESG_BUF_MASK;

    size_t to_copy = (count <= out_size - 1U) ? (size_t)count
                                              : (size_t)(out_size - 1U);
    // Skip the oldest bytes if the caller's buffer is smaller than count.
    uint32_t skipped = 0U;
    if ((size_t)count > to_copy) {
        skipped = (uint32_t)((size_t)count - to_copy);
        tail = (tail + skipped) & DMESG_BUF_MASK;
    }
    uint32_t slack = (DMESG_BUF_SIZE - count) + skipped;  // bytes writers may add before clobbering offset 0

    size_t done = 0U;
    while (done < to_copy) {
        size_t n = to_copy - done;
        if (n > DMESG_READ_CHUNK) n = DMESG_READ_CHUNK;
        uint32_t pos = (tail + (uint32_t)done) & DMESG_BUF_MASK;
        size_t first = (size_t)(DMESG_BUF_SIZE - pos);
        if (first > n) first = n;

        saved = taskENTER_CRITICAL_FROM_ISR();
        if (g_dmesg_gen != gen0) {
            // Clear raced mid-read: stop immediately so pre/post-clear data is
            // never spliced (DMG-H2).
            taskEXIT_CRITICAL_FROM_ISR(saved);
            break;
        }
        uint32_t appended = g_dmesg_head - head0;
        if (appended > slack + (uint32_t)done) {
            // Writers overtook this slice: what we would copy is no longer
            // the data we snapshotted.  Stop with what we have.
            taskEXIT_CRITICAL_FROM_ISR(saved);
            break;
        }
        memcpy(out + done, &g_dmesg_buf[pos], first);
        if (n > first) {
            memcpy(out + done + first, &g_dmesg_buf[0], n - first);
        }
        taskEXIT_CRITICAL_FROM_ISR(saved);
        done += n;
    }
    out[done] = '\0';
    return done;
}

void sentai_dmesg_clear(void) {
    UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    g_dmesg_count   = 0U;
    // Keep g_dmesg_head strictly monotonic and bump generation so concurrent
    // sliced readers never splice pre/post-clear data (DMG-H2).
    g_dmesg_gen++;
    g_dmesg_dropped = 0U;
    taskEXIT_CRITICAL_FROM_ISR(saved);
}

size_t sentai_dmesg_used(void) {
    return (size_t)g_dmesg_count;
}

uint32_t sentai_dmesg_dropped(void) {
    return g_dmesg_dropped;
}
