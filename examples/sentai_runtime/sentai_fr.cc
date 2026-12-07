// sentai_fr.cc — OP-S10-W13-T2 implementation.
//
// Multi-channel flight recorder.  Producers push items (best-effort,
// O(1), non-blocking).  Single recorder task drains queues → disk.
//
// First scope: frames channel fully implemented (operator priority for
// SafetyArucoBaseline debug); events + scalars implemented in simple
// CSV/text form per operator spec ("event type si TEXT, poate coma
// separated... nu vreau mai complicat de atat").  Kernel channel is a
// stub (no-op) until T-future.
//
// SIM-only initially; ARM port (FxUser sinks) deferred.

#include "sentai_fr.h"
#if defined(__arm__)
#include "sentai_dmesg.h"   // direct dmesg logging (no printf -> push_debug recursion)
#include "sentai_error.h"   // SERR_SYS_FR_LOCK_TIMEOUT
#endif

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>

// ── Threading model (operator spec 2026-05-18) ─────────────────────
// "sentai.fr trebuie sa fie independent de alte task-uri si nu trebuie
//  sa le incurce, e doar un jurnal de zbor"; followup: "nu decupla
//  de FreeRTOS".
//
// Producers acquire `s_lock` (BINARY semaphore — NOT a PI-mutex) for a
// brief slot memcpy and release.  The worker (in sentai_fr_task.cc)
// calls `sentai_fr_drain_round()` from this TU, which acquires the
// same lock briefly per item, copies into a static drain-side scratch,
// releases, then does I/O outside the lock.
//
// Why a binary semaphore, not xSemaphoreCreateMutex?  A FreeRTOS
// MUTEX is priority-inheriting; producer + drain contention tripped
// `xTaskPriorityDisinherit pxTCB == pxCurrentTCB` (FreeRTOS tasks.c).
// PI also entangles tasks' priorities — the opposite of "independent".
// A binary semaphore behaves as a non-PI mutex; held only briefly,
// no priority inversion is possible in practice.
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <time.h>
#define FR_HAVE_FREERTOS 1

#ifdef __arm__
extern "C" {
extern int sentai_fs_write(const char* path, const uint8_t* buf, int size);
extern int sentai_fs_append(const char* path, const uint8_t* buf, int size);
extern int sentai_fs_size(const char* path);
extern int sentai_fs_makedirs(const char* path);
extern uint32_t vPortGetRunTimeCounterValue(void);
}
#endif

// ============================================================================
// Per-channel slot pools (static, .sdram_bss when on ARM).
// ============================================================================
namespace {

// ── Frames pool ────────────────────────────────────────────────────────
// On ARM the pool defaults are 8 × 320×240 (~614 KB) — must live in
// SDRAM because m_data is only 224 KB.  The explicit `"aw",%nobits`
// assembler attributes match the NOLOAD type of the linker section
// (otherwise GCC emits .sdram_bss as PROGBITS and the assembler warns).
// SIM build keeps the pool in default .bss with no linker constraints.
#ifdef __arm__
#define SENTAI_FR_POOL_ATTR  __attribute__((section(".sdram_bss,\"aw\",%nobits @")))
#else
#define SENTAI_FR_POOL_ATTR
#endif
struct FrameSlot {
    uint8_t   data[SENTAI_FR_FRAMES_BYTES];
    int       w, h;
    int       n_dets;
    uint32_t  seq;
    uint32_t  ts_ms;
};
static FrameSlot s_frame_pool[SENTAI_FR_FRAMES_SLOTS] SENTAI_FR_POOL_ATTR;

// ── Events pool ────────────────────────────────────────────────────────
// 256 × 120 B ≈ 30 KB.  ARM: routed to .sdram_bss (m_data is 224 KB and
// shared with the rest of the firmware's DTCM .bss).
struct EventSlot {
    uint32_t  ts_ms;
    char      type[SENTAI_FR_EVENT_TYPE_LEN];
    char      text[SENTAI_FR_EVENT_TEXT_LEN];
};
static EventSlot s_event_pool[SENTAI_FR_EVENTS_SLOTS] SENTAI_FR_POOL_ATTR;

// ── Scalars pool ───────────────────────────────────────────────────────
// 1024 × 32 B = 32 KB.  ARM: routed to .sdram_bss (same reason as events).
struct ScalarSlot {
    uint32_t  ts_ms;
    char      label[SENTAI_FR_SCALAR_LABEL_LEN];
    double    value;
};
static ScalarSlot s_scalar_pool[SENTAI_FR_SCALARS_SLOTS] SENTAI_FR_POOL_ATTR;

struct DebugSlot {
    uint16_t len;
    char     text[SENTAI_FR_DEBUG_TEXT_LEN];
};
static DebugSlot s_debug_pool[SENTAI_FR_DEBUG_SLOTS] SENTAI_FR_POOL_ATTR;

// ── Per-channel runtime state (mutex-protected) ────────────────────────
struct ChanState {
    sentai_fr_channel_stats_t stats{};
    uint32_t   head = 0;            // next slot to WRITE (producer)
    uint32_t   tail = 0;            // next slot to READ (recorder)
    uint32_t   consec_fails = 0;    // consecutive I/O failures
    uint32_t   backoff_rounds = 0;  // remaining rounds to skip after I/O fail streak
    // (queue depth = head - tail; capacity = pool size; modular)
};
static ChanState s_chans[SENTAI_FR_CH__COUNT];
static bool s_inited = false;
static volatile TaskHandle_t s_fr_worker_handle = nullptr;

static constexpr uint32_t kFailBackoffThreshold = 10u;
static constexpr uint32_t kFailBackoffRounds    = 50u;  // 50 * 20 ms = 1 s

inline uint32_t pool_size_for(sentai_fr_channel_t c) {
    switch (c) {
    case SENTAI_FR_CH_FRAMES:  return SENTAI_FR_FRAMES_SLOTS;
    case SENTAI_FR_CH_EVENTS:  return SENTAI_FR_EVENTS_SLOTS;
    case SENTAI_FR_CH_SCALARS: return SENTAI_FR_SCALARS_SLOTS;
    case SENTAI_FR_CH_DEBUG:   return SENTAI_FR_DEBUG_SLOTS;
    default: return 0;
    }
}

// ── Per-channel mutexes (FreeRTOS static mutexes with priority inheritance) ──
// Each channel has its own mutex so a 76 KB frame memcpy never blocks
// printf() -> push_debug(), and events/scalars never contend with frames.
// Every take is bounded; a timed-out producer drops its item and counts it.
static StaticSemaphore_t s_lock_bufs[SENTAI_FR_CH__COUNT];
static SemaphoreHandle_t s_locks[SENTAI_FR_CH__COUNT] = {};
static constexpr uint32_t kPushLockMs   = 200;
static constexpr uint32_t kConfigLockMs = 2000;
static uint32_t s_lock_timeouts = 0;

inline void mu_init() {
    const bool sched_started = (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);
    if (sched_started) taskENTER_CRITICAL();
    for (int i = 1; i < SENTAI_FR_CH__COUNT; ++i) {
        if (!s_locks[i]) {
            s_locks[i] = xSemaphoreCreateMutexStatic(&s_lock_bufs[i]);
        }
    }
    if (sched_started) taskEXIT_CRITICAL();
}

// Producers used to signal the worker via a counting semaphore; that
// mechanism was removed when the worker switched to a 20 ms polling
// schedule (see sentai_fr_task.cc).  Keep a no-op so existing
// push_* sites still compile.
inline void wake_post() {}

// Scoped bounded per-channel lock.  `ok` false = not acquired within the
// bound: caller must not touch channel state and must return (drop / retry).
// `locked` is set ONLY when xSemaphoreTake() actually returned pdTRUE so
// ~MuGuard NEVER gives a mutex it did not take (FR-C2).
struct MuGuard {
    SemaphoreHandle_t h;
    bool ok;
    bool locked;
    explicit MuGuard(sentai_fr_channel_t ch, uint32_t ms = kPushLockMs)
        : h((ch > 0 && ch < SENTAI_FR_CH__COUNT) ? s_locks[ch] : nullptr),
          ok(false),
          locked(false) {
        if (!h) {
            // Pre-init single-threaded (early boot before sentai_fr_init)
            ok = true;
            locked = false;
        } else if (xSemaphoreTake(h, pdMS_TO_TICKS(ms)) == pdTRUE) {
            ok = true;
            locked = true;
        }
    }
    ~MuGuard() {
        if (locked && h) {
            xSemaphoreGive(h);
        }
    }
    MuGuard(const MuGuard&) = delete;
    MuGuard& operator=(const MuGuard&) = delete;
};

// Producer lock timeout: atomic increment, and log every 64th directly to
// sentai_dmesg() (NOT SERR_LOG/printf, which would recurse into push_debug).
inline int lock_timeout_(bool from_debug_push) {
    uint32_t n = __atomic_add_fetch(&s_lock_timeouts, 1u, __ATOMIC_RELAXED);
#if defined(__arm__)
    if (!from_debug_push && (n & 63u) == 1u) {
        sentai_dmesg(DMESG_WARN, "E:%04X:%lu",
                     (unsigned)SERR_SYS_FR_LOCK_TIMEOUT, (unsigned long)n);
    }
#else
    (void)n;
    (void)from_debug_push;
#endif
    return SENTAI_FR_ERR_FULL;   // same contract as a full queue: dropped
}

static uint32_t fr_now_ms_() {
#if defined(__arm__)
    return vPortGetRunTimeCounterValue() / 1000u;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000ULL + ts.tv_nsec / 1000000ULL);
#endif
}

// Recorder thread lives in sentai_fr_task.cc (split for clarity,
// mirrors sentai_safety / sentai_safety_task).  Public callers reach
// it via sentai_fr_task_start / sentai_fr_task_stop declared in
// sentai_fr_task.h.

#ifndef __arm__
static FILE* s_events_fp  = nullptr;
static FILE* s_scalars_fp = nullptr;
static FILE* s_debug_fp   = nullptr;

inline bool mkdir_p(const char* path) {
    if (!path || !*path) return false;
    struct stat st;
    if (stat(path, &st) == 0) return S_ISDIR(st.st_mode);
    return mkdir(path, 0755) == 0;
}

inline FILE* open_append_(const char* path, const char* header) {
    FILE* fp = fopen(path, "ab");
    if (!fp) return nullptr;
    // Write header only if file is empty (new).
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    if (sz == 0 && header) {
        fputs(header, fp);
        fputc('\n', fp);
        fflush(fp);
    }
    return fp;
}
#endif

inline void copy_str_(char* dst, size_t cap, const char* src) {
    if (cap == 0) return;
    if (!src) { dst[0] = 0; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = 0;
}

inline void sanitise_csv_(char* s) {
    // Replace control chars + commas with spaces so the CSV stays
    // line-oriented even on weird input.
    for (; *s; ++s) {
        if (*s == ',' || *s == '\n' || *s == '\r') *s = ' ';
    }
}

inline void record_io_result_(ChanState& c, bool ok, uint32_t count) {
    if (ok) {
        c.stats.writes_ok += count;
        c.consec_fails = 0;
    } else {
        c.stats.writes_fail += count;
        c.consec_fails++;
        if (c.consec_fails >= kFailBackoffThreshold) {
            c.backoff_rounds = kFailBackoffRounds;
            c.consec_fails = 0;
        }
    }
}

}  // namespace

// ============================================================================
// Public API
// ============================================================================

extern "C" int sentai_fr_init(void) {
    mu_init();
    if (s_inited) return SENTAI_FR_OK;
    for (int i = 1; i < SENTAI_FR_CH__COUNT; ++i) {
        MuGuard g((sentai_fr_channel_t)i, kConfigLockMs);
        if (!g.ok) return SENTAI_FR_ERR_STATE;
        s_chans[i] = ChanState{};
    }
    s_inited = true;
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_open(sentai_fr_channel_t ch, const char* path) {
    if (ch <= 0 || ch >= SENTAI_FR_CH__COUNT) return SENTAI_FR_ERR_UNKNOWN;
    if (!path || !*path) return SENTAI_FR_ERR_PARAMS;
    if (strlen(path) >= sizeof(s_chans[0].stats.path)) return SENTAI_FR_ERR_PARAMS;
    mu_init();
#ifdef __arm__
    // ARM: create/header the sink file BEFORE taking the channel lock --
    // SD I/O (FileX append/write/makedirs, up to the 2 s FS-lock bound) must
    // not hold any channel mutex.  Fail cleanly without enabling the channel
    // if SD I/O fails (FR-C3 / FR-H1).
    if (ch == SENTAI_FR_CH_FRAMES) {
        if (!sentai_fs_makedirs(path)) return SENTAI_FR_ERR_IO;
    } else if (ch == SENTAI_FR_CH_EVENTS) {
        if (sentai_fs_size(path) <= 0) {
            static const char hdr[] = "# sentai.fr events  ts_ms,type,text\n";
            if (sentai_fs_append(path, (const uint8_t*)hdr, (int)(sizeof(hdr) - 1)) <= 0) {
                return SENTAI_FR_ERR_IO;
            }
        }
    } else if (ch == SENTAI_FR_CH_SCALARS) {
        if (sentai_fs_size(path) <= 0) {
            static const char hdr[] = "# sentai.fr scalars  ts_ms,label,value\n";
            if (sentai_fs_append(path, (const uint8_t*)hdr, (int)(sizeof(hdr) - 1)) <= 0) {
                return SENTAI_FR_ERR_IO;
            }
        }
    } else if (ch == SENTAI_FR_CH_DEBUG) {
        // Do not truncate an existing debug file on re-open; create only if absent.
        if (sentai_fs_size(path) < 0) {
            uint8_t empty = 0;
            if (sentai_fs_write(path, &empty, 0) <= 0) {
                return SENTAI_FR_ERR_IO;
            }
        }
    }
#endif
    MuGuard g(ch, kConfigLockMs);
    if (!g.ok) return SENTAI_FR_ERR_STATE;
    ChanState& c = s_chans[ch];
#ifndef __arm__
    // Frames: path = dir
    if (ch == SENTAI_FR_CH_FRAMES) {
        if (!mkdir_p(path)) {
            struct stat st;
            if (stat(path, &st) != 0 || !S_ISDIR(st.st_mode)) {
                return SENTAI_FR_ERR_IO;
            }
        }
    } else if (ch == SENTAI_FR_CH_EVENTS) {
        if (s_events_fp) { fclose(s_events_fp); s_events_fp = nullptr; }
        s_events_fp = open_append_(path, "# sentai.fr events  ts_ms,type,text");
        if (!s_events_fp) return SENTAI_FR_ERR_IO;
    } else if (ch == SENTAI_FR_CH_SCALARS) {
        if (s_scalars_fp) { fclose(s_scalars_fp); s_scalars_fp = nullptr; }
        s_scalars_fp = open_append_(path, "# sentai.fr scalars  ts_ms,label,value");
        if (!s_scalars_fp) return SENTAI_FR_ERR_IO;
    } else if (ch == SENTAI_FR_CH_DEBUG) {
        if (s_debug_fp) { fclose(s_debug_fp); s_debug_fp = nullptr; }
        s_debug_fp = open_append_(path, nullptr);
        if (!s_debug_fp) return SENTAI_FR_ERR_IO;
    } else if (ch == SENTAI_FR_CH_KERNEL) {
        // Stub T1 — kernel mirror added later.
    }
#endif
    c.stats.enabled = 1;
    copy_str_(c.stats.path, sizeof(c.stats.path), path);
    c.head = c.tail = 0;
    c.stats.queue_depth = 0;
    c.consec_fails = 0;
    c.backoff_rounds = 0;
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_close(sentai_fr_channel_t ch) {
    if (ch <= 0 || ch >= SENTAI_FR_CH__COUNT) return SENTAI_FR_ERR_UNKNOWN;
    MuGuard g(ch, kConfigLockMs);
    if (!g.ok) return SENTAI_FR_ERR_STATE;
    s_chans[ch].stats.enabled = 0;
#ifndef __arm__
    if (ch == SENTAI_FR_CH_EVENTS && s_events_fp) {
        fflush(s_events_fp); fclose(s_events_fp); s_events_fp = nullptr;
    }
    if (ch == SENTAI_FR_CH_SCALARS && s_scalars_fp) {
        fflush(s_scalars_fp); fclose(s_scalars_fp); s_scalars_fp = nullptr;
    }
    if (ch == SENTAI_FR_CH_DEBUG && s_debug_fp) {
        fflush(s_debug_fp); fclose(s_debug_fp); s_debug_fp = nullptr;
    }
#endif
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_push_frame(const uint8_t* gray, int w, int h,
                                      int n_dets, uint32_t seq, uint32_t ts_ms) {
    if (!gray || w <= 0 || h <= 0) return SENTAI_FR_ERR_PARAMS;
    if (w > SENTAI_FR_FRAMES_MAX_W || h > SENTAI_FR_FRAMES_MAX_H)
        return SENTAI_FR_ERR_PARAMS;
    MuGuard g(SENTAI_FR_CH_FRAMES);
    if (!g.ok) return lock_timeout_(false);
    ChanState& c = s_chans[SENTAI_FR_CH_FRAMES];
    if (!c.stats.enabled) return SENTAI_FR_OK;  // silent no-op
    c.stats.pushes_total++;
    uint32_t depth = c.head - c.tail;
    if (depth >= SENTAI_FR_FRAMES_SLOTS) {
        c.stats.drops_full++;
        return SENTAI_FR_ERR_FULL;
    }
    FrameSlot& slot = s_frame_pool[c.head % SENTAI_FR_FRAMES_SLOTS];
    memcpy(slot.data, gray, (size_t)w * (size_t)h);
    slot.w = w; slot.h = h; slot.n_dets = n_dets;
    slot.seq = seq; slot.ts_ms = ts_ms;
    c.head++;
    depth = c.head - c.tail;
    if (depth > c.stats.worst_queue_depth) c.stats.worst_queue_depth = depth;
    c.stats.queue_depth = depth;
    c.stats.pushes_accepted++;
    wake_post();
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_push_event(const char* type, const char* text) {
    if (!type) type = "";
    if (!text) text = "";
    MuGuard g(SENTAI_FR_CH_EVENTS);
    if (!g.ok) return lock_timeout_(false);
    ChanState& c = s_chans[SENTAI_FR_CH_EVENTS];
    if (!c.stats.enabled) return SENTAI_FR_OK;
    c.stats.pushes_total++;
    uint32_t depth = c.head - c.tail;
    if (depth >= SENTAI_FR_EVENTS_SLOTS) {
        c.stats.drops_full++;
        return SENTAI_FR_ERR_FULL;
    }
    EventSlot& slot = s_event_pool[c.head % SENTAI_FR_EVENTS_SLOTS];
    slot.ts_ms = fr_now_ms_();
    copy_str_(slot.type, sizeof(slot.type), type);
    copy_str_(slot.text, sizeof(slot.text), text);
    sanitise_csv_(slot.type);
    sanitise_csv_(slot.text);
    c.head++;
    depth = c.head - c.tail;
    if (depth > c.stats.worst_queue_depth) c.stats.worst_queue_depth = depth;
    c.stats.queue_depth = depth;
    c.stats.pushes_accepted++;
    wake_post();
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_push_scalar(const char* label, double value,
                                       uint32_t ts_ms) {
    if (!label) label = "";
    MuGuard g(SENTAI_FR_CH_SCALARS);
    if (!g.ok) return lock_timeout_(false);
    ChanState& c = s_chans[SENTAI_FR_CH_SCALARS];
    if (!c.stats.enabled) return SENTAI_FR_OK;
    c.stats.pushes_total++;
    uint32_t depth = c.head - c.tail;
    if (depth >= SENTAI_FR_SCALARS_SLOTS) {
        c.stats.drops_full++;
        return SENTAI_FR_ERR_FULL;
    }
    ScalarSlot& slot = s_scalar_pool[c.head % SENTAI_FR_SCALARS_SLOTS];
    slot.ts_ms = ts_ms ? ts_ms : fr_now_ms_();
    copy_str_(slot.label, sizeof(slot.label), label);
    sanitise_csv_(slot.label);
    slot.value = value;
    c.head++;
    depth = c.head - c.tail;
    if (depth > c.stats.worst_queue_depth) c.stats.worst_queue_depth = depth;
    c.stats.queue_depth = depth;
    c.stats.pushes_accepted++;
    wake_post();
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_push_debug(const char* data, int len) {
    if (!data || len <= 0) return SENTAI_FR_ERR_PARAMS;
#ifdef __arm__
    if (xPortIsInsideInterrupt()) return SENTAI_FR_OK;
#endif
    // Suppress re-entrant debug pushes from the FR worker itself (FR-C3):
    // FileX error prints during drain must never feed back into the debug ring.
    TaskHandle_t wh = s_fr_worker_handle;
    if (wh != nullptr && xTaskGetCurrentTaskHandle() == wh) {
        return SENTAI_FR_OK;
    }
    MuGuard g(SENTAI_FR_CH_DEBUG);
    if (!g.ok) return lock_timeout_(true);
    ChanState& c = s_chans[SENTAI_FR_CH_DEBUG];
    if (!c.stats.enabled) return SENTAI_FR_OK;
    c.stats.pushes_total++;
    uint32_t depth = c.head - c.tail;
    if (depth >= SENTAI_FR_DEBUG_SLOTS) {
        c.stats.drops_full++;
        return SENTAI_FR_ERR_FULL;
    }
    DebugSlot& slot = s_debug_pool[c.head % SENTAI_FR_DEBUG_SLOTS];
    int n = len;
    if (n > SENTAI_FR_DEBUG_TEXT_LEN) n = SENTAI_FR_DEBUG_TEXT_LEN;
    memcpy(slot.text, data, (size_t)n);
    slot.len = (uint16_t)n;
    c.head++;
    depth = c.head - c.tail;
    if (depth > c.stats.worst_queue_depth) c.stats.worst_queue_depth = depth;
    c.stats.queue_depth = depth;
    c.stats.pushes_accepted++;
    wake_post();
    return SENTAI_FR_OK;
}

extern "C" int sentai_fr_get_stats(sentai_fr_channel_t ch,
                                     sentai_fr_channel_stats_t* out) {
    if (!out) return SENTAI_FR_ERR_PARAMS;
    if (ch <= 0 || ch >= SENTAI_FR_CH__COUNT) return SENTAI_FR_ERR_UNKNOWN;
    MuGuard g(ch, kConfigLockMs);
    if (!g.ok) return SENTAI_FR_ERR_STATE;
    *out = s_chans[ch].stats;
    return SENTAI_FR_OK;
}

// ============================================================================
// Recorder task — drains queues to disk.
// ============================================================================
namespace {

// Drain-side scratch buffers — ALL static in .sdram_bss on ARM so the FR
// worker task stack stays tiny (FR-C1).  Only the single worker task reads
// or writes these buffers sequentially.
//
// DrainFrameBuf places a 64-byte header prefix immediately before FrameSlot
// (whose first member is `data[]`), allowing a single contiguous
// sentai_fs_write() for PGM header + pixel payload with zero extra SDRAM copy.
struct DrainFrameBuf {
    uint8_t   header_pad[64];
    FrameSlot snap;
};
static_assert(offsetof(FrameSlot, data) == 0,
              "FrameSlot::data must be at offset 0 for contiguous PGM write");
static_assert(offsetof(DrainFrameBuf, snap) == 64,
              "DrainFrameBuf::snap must immediately follow header_pad[64]");

static DrainFrameBuf s_drain_frame SENTAI_FR_POOL_ATTR;
static char s_drain_path[128] SENTAI_FR_POOL_ATTR;
static char s_drain_frame_path[256] SENTAI_FR_POOL_ATTR;

#ifdef __arm__
static constexpr int kEventBatchMax  = 5;   // 5 * <=684 B = 3420 B <= 4096 B
static constexpr int kScalarBatchMax = 48;  // 48 * <=64 B = 3072 B <= 4096 B
static EventSlot  s_event_batch[kEventBatchMax] SENTAI_FR_POOL_ATTR;
static char       s_event_linebuf[4096] SENTAI_FR_POOL_ATTR;
static ScalarSlot s_scalar_batch[kScalarBatchMax] SENTAI_FR_POOL_ATTR;
static char       s_scalar_linebuf[4096] SENTAI_FR_POOL_ATTR;
static char       s_debug_batchbuf[4096] SENTAI_FR_POOL_ATTR;
#else
static EventSlot  s_drain_snap_event;
static ScalarSlot s_drain_snap_scalar;
static DebugSlot  s_drain_snap_debug;
#endif

// Drain one frame slot if available.  Returns true on consumed.
bool drain_one_frame_() {
    {
        MuGuard g(SENTAI_FR_CH_FRAMES);
        if (!g.ok) return false;
        ChanState& c = s_chans[SENTAI_FR_CH_FRAMES];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return false; }
        if (c.tail == c.head || !c.stats.enabled) return false;
        // Copy into static drain-side scratch under the lock; the
        // pool slot becomes safe to recycle as soon as we release.
        s_drain_frame.snap = s_frame_pool[c.tail % SENTAI_FR_FRAMES_SLOTS];
        copy_str_(s_drain_path, sizeof(s_drain_path), c.stats.path);
        c.tail++;
        c.stats.queue_depth = c.head - c.tail;
    }
    // I/O outside the mutex.
    const FrameSlot& snap = s_drain_frame.snap;
    snprintf(s_drain_frame_path, sizeof(s_drain_frame_path),
             "%s/t%08u_n%d_f%06u.pgm",
             s_drain_path, (unsigned)snap.ts_ms, snap.n_dets, (unsigned)snap.seq);
    bool ok = false;
    const size_t expected = (size_t)snap.w * (size_t)snap.h;
#ifdef __arm__
    char hdr[64];
    int hdr_len = snprintf(hdr, sizeof(hdr), "P5\n%d %d\n255\n", snap.w, snap.h);
    if (hdr_len > 0 && hdr_len <= (int)sizeof(s_drain_frame.header_pad) &&
        expected <= SENTAI_FR_FRAMES_BYTES) {
        uint8_t* start = s_drain_frame.header_pad + (sizeof(s_drain_frame.header_pad) - (size_t)hdr_len);
        memcpy(start, hdr, (size_t)hdr_len);
        ok = (sentai_fs_write(s_drain_frame_path, start, hdr_len + (int)expected) > 0);
    }
#else
    FILE* fp = fopen(s_drain_frame_path, "wb");
    if (fp) {
        fprintf(fp, "P5\n%d %d\n255\n", snap.w, snap.h);
        ok = (fwrite(snap.data, 1, expected, fp) == expected);
        fclose(fp);
    }
#endif
    {
        MuGuard g(SENTAI_FR_CH_FRAMES);
        if (g.ok) {
            record_io_result_(s_chans[SENTAI_FR_CH_FRAMES], ok, 1u);
        }
    }
    return true;
}

#ifdef __arm__
// Batched event drain (ARM): snapshot up to kEventBatchMax slots under lock,
// format CSV lines and perform ONE FileX append (<= 4 KiB) outside lock.
static uint32_t drain_events_batch_() {
    int cnt = 0;
    {
        MuGuard g(SENTAI_FR_CH_EVENTS);
        if (!g.ok) return 0;
        ChanState& c = s_chans[SENTAI_FR_CH_EVENTS];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return 0; }
        if (c.tail == c.head || !c.stats.enabled) return 0;
        while (c.tail != c.head && cnt < kEventBatchMax) {
            s_event_batch[cnt++] = s_event_pool[c.tail % SENTAI_FR_EVENTS_SLOTS];
            c.tail++;
        }
        c.stats.queue_depth = c.head - c.tail;
        copy_str_(s_drain_path, sizeof(s_drain_path), c.stats.path);
    }
    if (cnt <= 0) return 0;
    int off = 0;
    for (int i = 0; i < cnt; ++i) {
        const EventSlot& e = s_event_batch[i];
        int rem = (int)sizeof(s_event_linebuf) - off;
        if (rem <= 1) break;
        int n = snprintf(s_event_linebuf + off, (size_t)rem, "%u,%s,%s\n",
                         (unsigned)e.ts_ms, e.type, e.text);
        if (n <= 0) continue;
        if (n >= rem) n = rem - 1;
        off += n;
    }
    bool ok = (off > 0) &&
              (sentai_fs_append(s_drain_path, (const uint8_t*)s_event_linebuf, off) > 0);
    {
        MuGuard g(SENTAI_FR_CH_EVENTS);
        if (g.ok) {
            record_io_result_(s_chans[SENTAI_FR_CH_EVENTS], ok, (uint32_t)cnt);
        }
    }
    return (uint32_t)cnt;
}

// Batched scalar drain (ARM): snapshot up to kScalarBatchMax slots under lock,
// format snprintf OUTSIDE the mutex (FR-C3), and issue ONE FileX append (<= 4 KiB).
static uint32_t drain_scalars_batch_() {
    int cnt = 0;
    {
        MuGuard g(SENTAI_FR_CH_SCALARS);
        if (!g.ok) return 0;
        ChanState& c = s_chans[SENTAI_FR_CH_SCALARS];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return 0; }
        if (c.tail == c.head || !c.stats.enabled) return 0;
        while (c.tail != c.head && cnt < kScalarBatchMax) {
            s_scalar_batch[cnt++] = s_scalar_pool[c.tail % SENTAI_FR_SCALARS_SLOTS];
            c.tail++;
        }
        c.stats.queue_depth = c.head - c.tail;
        copy_str_(s_drain_path, sizeof(s_drain_path), c.stats.path);
    }
    if (cnt <= 0) return 0;
    int off = 0;
    for (int i = 0; i < cnt; ++i) {
        const ScalarSlot& s = s_scalar_batch[i];
        int rem = (int)sizeof(s_scalar_linebuf) - off;
        if (rem <= 1) break;
        int n = snprintf(s_scalar_linebuf + off, (size_t)rem, "%u,%s,%.9g\n",
                         (unsigned)s.ts_ms, s.label, s.value);
        if (n <= 0) continue;
        if (n >= rem) n = rem - 1;
        off += n;
    }
    bool ok = (off > 0) &&
              (sentai_fs_append(s_drain_path, (const uint8_t*)s_scalar_linebuf, off) > 0);
    {
        MuGuard g(SENTAI_FR_CH_SCALARS);
        if (g.ok) {
            record_io_result_(s_chans[SENTAI_FR_CH_SCALARS], ok, (uint32_t)cnt);
        }
    }
    return (uint32_t)cnt;
}

// Batched debug drain (ARM): coalesce pending raw chunks into <= 4 KiB static
// buffer and issue ONE FileX append per 20 ms round (FR-C3).
static uint32_t drain_debug_batch_() {
    int off = 0;
    int cnt = 0;
    {
        MuGuard g(SENTAI_FR_CH_DEBUG);
        if (!g.ok) return 0;
        ChanState& c = s_chans[SENTAI_FR_CH_DEBUG];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return 0; }
        if (c.tail == c.head || !c.stats.enabled) return 0;
        while (c.tail != c.head) {
            const DebugSlot& d = s_debug_pool[c.tail % SENTAI_FR_DEBUG_SLOTS];
            int n = (int)d.len;
            if (n > SENTAI_FR_DEBUG_TEXT_LEN) n = SENTAI_FR_DEBUG_TEXT_LEN;
            if (n > 0 && off + n > (int)sizeof(s_debug_batchbuf)) break;
            if (n > 0) {
                memcpy(s_debug_batchbuf + off, d.text, (size_t)n);
                off += n;
            }
            c.tail++;
            cnt++;
        }
        c.stats.queue_depth = c.head - c.tail;
        copy_str_(s_drain_path, sizeof(s_drain_path), c.stats.path);
    }
    if (cnt <= 0 || off <= 0) return (uint32_t)cnt;
    bool ok = (sentai_fs_append(s_drain_path, (const uint8_t*)s_debug_batchbuf, off) > 0);
    {
        MuGuard g(SENTAI_FR_CH_DEBUG);
        if (g.ok) {
            record_io_result_(s_chans[SENTAI_FR_CH_DEBUG], ok, (uint32_t)cnt);
        }
    }
    return (uint32_t)cnt;
}
#else
bool drain_one_event_() {
    FILE* fp;
    {
        MuGuard g(SENTAI_FR_CH_EVENTS);
        if (!g.ok) return false;
        ChanState& c = s_chans[SENTAI_FR_CH_EVENTS];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return false; }
        if (c.tail == c.head || !c.stats.enabled) return false;
        s_drain_snap_event = s_event_pool[c.tail % SENTAI_FR_EVENTS_SLOTS];
        c.tail++;
        c.stats.queue_depth = c.head - c.tail;
        fp = s_events_fp;
    }
    if (!fp) return true;
    bool ok = (fprintf(fp, "%u,%s,%s\n",
                       (unsigned)s_drain_snap_event.ts_ms,
                       s_drain_snap_event.type,
                       s_drain_snap_event.text) > 0);
    fflush(fp);
    MuGuard g(SENTAI_FR_CH_EVENTS);
    if (g.ok) record_io_result_(s_chans[SENTAI_FR_CH_EVENTS], ok, 1u);
    return true;
}

bool drain_one_scalar_() {
    FILE* fp;
    {
        MuGuard g(SENTAI_FR_CH_SCALARS);
        if (!g.ok) return false;
        ChanState& c = s_chans[SENTAI_FR_CH_SCALARS];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return false; }
        if (c.tail == c.head || !c.stats.enabled) return false;
        s_drain_snap_scalar = s_scalar_pool[c.tail % SENTAI_FR_SCALARS_SLOTS];
        c.tail++;
        c.stats.queue_depth = c.head - c.tail;
        fp = s_scalars_fp;
    }
    if (!fp) return true;
    bool ok = (fprintf(fp, "%u,%s,%.9g\n",
                       (unsigned)s_drain_snap_scalar.ts_ms,
                       s_drain_snap_scalar.label,
                       s_drain_snap_scalar.value) > 0);
    fflush(fp);
    MuGuard g(SENTAI_FR_CH_SCALARS);
    if (g.ok) record_io_result_(s_chans[SENTAI_FR_CH_SCALARS], ok, 1u);
    return true;
}

bool drain_one_debug_() {
    FILE* fp;
    {
        MuGuard g(SENTAI_FR_CH_DEBUG);
        if (!g.ok) return false;
        ChanState& c = s_chans[SENTAI_FR_CH_DEBUG];
        if (c.backoff_rounds > 0) { c.backoff_rounds--; return false; }
        if (c.tail == c.head || !c.stats.enabled) return false;
        s_drain_snap_debug = s_debug_pool[c.tail % SENTAI_FR_DEBUG_SLOTS];
        c.tail++;
        c.stats.queue_depth = c.head - c.tail;
        fp = s_debug_fp;
    }
    bool ok = false;
    if (fp && s_drain_snap_debug.len > 0) {
        ok = (fwrite(s_drain_snap_debug.text, 1, s_drain_snap_debug.len, fp) == s_drain_snap_debug.len);
        fflush(fp);
    }
    MuGuard g(SENTAI_FR_CH_DEBUG);
    if (g.ok) record_io_result_(s_chans[SENTAI_FR_CH_DEBUG], ok, 1u);
    return true;
}
#endif

}  // namespace

// Public drain primitive — called by the worker task in
// sentai_fr_task.cc.  Best-effort: bounded work per channel per round
// so a single noisy channel cannot starve the others.
// Returns the total number of items consumed across all channels.
extern "C" uint32_t sentai_fr_drain_round(void) {
    uint32_t n = 0;
    for (int i = 0; i < 8 && drain_one_frame_();  ++i) ++n;
#ifdef __arm__
    n += drain_events_batch_();
    n += drain_scalars_batch_();   // one bounded SD append per round
    n += drain_debug_batch_();     // one bounded SD append per round
#else
    for (int i = 0; i < 8 && drain_one_event_();  ++i) ++n;
    for (int i = 0; i < 8 && drain_one_scalar_(); ++i) ++n;
    for (int i = 0; i < 32 && drain_one_debug_(); ++i) ++n;
#endif
    return n;
}

// Internal entry points used by sentai_fr_task.cc.
extern "C" void sentai_fr_internal_mu_init(void) { mu_init(); }
extern "C" void sentai_fr_internal_set_worker(void* handle) {
    s_fr_worker_handle = (TaskHandle_t)handle;
}
