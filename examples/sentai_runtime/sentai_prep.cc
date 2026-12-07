// sentai_prep.cc — pre-processed camera-frame slot table.
// See sentai_prep.h for the design contract.
//
// Pure storage + atomic-publish layer.  No image processing, no PXP
// calls — those live in the producer (PrepTask on ARM,
// camera_bridge_recv on SIM).  This file is identical on both targets;
// the SENTAI_PREP_BSS macro picks the right linker section.

#include "sentai_prep.h"
#include "sentai_error.h"

#include <FreeRTOS.h>
#if !defined(SENTAI_PLATFORM_SIM)
#include <semphr.h>
#endif
#include <task.h>

#include <stdint.h>
#include <stdio.h>     // SERR_LOG → printf
#include <string.h>

#if defined(SENTAI_PLATFORM_SIM) || !defined(__arm__)
  #define SENTAI_PREP_BSS    /* nothing — host-side .bss is fine */
  #define SENTAI_PREP_DMB()  /* no barrier needed on x86 single-core */
#else
  #define SENTAI_PREP_BSS    __attribute__((section(".sdram_bss"), aligned(64)))
  // Cortex-M7 Data Memory Barrier — flushes write buffer so the
  // seq increment is visible to other masters (including ISR readers)
  // strictly after the slot buffer write.
  #define SENTAI_PREP_DMB()  __asm volatile ("dmb" ::: "memory")
#endif

// =========================================================================
// Slot static descriptors (compile-time).
// =========================================================================

// Dims — match the design table in sentai_prep.h.
#define GRAY_NATIVE_W   320
#define GRAY_NATIVE_H   240
#define RGB_64_W         64
#define RGB_64_H         64
#define GRAY_64_W        64
#define GRAY_64_H        64
#define TPU_RGB_W       640
#define TPU_RGB_H       480
#define FLOW_GRAY_W      80
#define FLOW_GRAY_H      60

typedef struct {
    sentai_prep_fmt_t fmt;
    int   max_w;
    int   max_h;
    int   buf_size;          // bytes
} slot_desc_t;

static const slot_desc_t s_desc[SENTAI_PREP_SLOT_COUNT] = {
    [SENTAI_PREP_SLOT_GRAY_NATIVE] = {
        SENTAI_PREP_FMT_Y8,     GRAY_NATIVE_W, GRAY_NATIVE_H,
        GRAY_NATIVE_W * GRAY_NATIVE_H,
    },
    [SENTAI_PREP_SLOT_RGB_64] = {
        SENTAI_PREP_FMT_RGB888, RGB_64_W,      RGB_64_H,
        RGB_64_W * RGB_64_H * 3,
    },
    [SENTAI_PREP_SLOT_GRAY_64] = {
        SENTAI_PREP_FMT_Y8,     GRAY_64_W,     GRAY_64_H,
        GRAY_64_W * GRAY_64_H,
    },
    [SENTAI_PREP_SLOT_TPU_RGB] = {
        SENTAI_PREP_FMT_RGB888, TPU_RGB_W,     TPU_RGB_H,
        TPU_RGB_W * TPU_RGB_H * 3,
    },
    [SENTAI_PREP_SLOT_FLOW_GRAY_80x60] = {
        SENTAI_PREP_FMT_Y8,     FLOW_GRAY_W,   FLOW_GRAY_H,
        FLOW_GRAY_W * FLOW_GRAY_H,
    },
};

// =========================================================================
// Per-slot mutable state.
// =========================================================================
typedef struct {
    uint8_t  refcount;        // 0 = disabled, >=1 = producer fires this slot
    uint8_t  frame_div;       // 1 = every frame, N = every N-th frame
    uint8_t  frame_counter;   // counts up to frame_div-1, then triggers + resets
    uint8_t  pub_idx;         // 0 or 1: latest published ping-pong bank (seq & 1u)
    uint8_t  wr_idx;          // 0 or 1: bank handed out by _begin_write()
    uint8_t  _pad[3];
    uint32_t seq;             // monotonic; bumped by _commit() after DMB
    uint32_t wr_seq;          // seq + 1 set at _begin_write() before pixel writes
    int      cur_w[2];        // produced dims per ping-pong bank
    int      cur_h[2];
} slot_state_t;

static slot_state_t s_state[SENTAI_PREP_SLOT_COUNT];

// =========================================================================
// Slot buffers — separate static allocations so the linker can place
// them all in .sdram_bss explicitly (no anonymous union sharing).
// All active slots are ping-pong [2] and 64-byte aligned (multiple of
// 32-byte Cortex-M7 D-cache line).  s_buf_tpu_rgb (900 KB) is unused on
// ARM board (only SIM/EMU frame backend produces it) and gated out there.
// =========================================================================
#if defined(SENTAI_PLATFORM_SIM) || defined(SENTAI_ARM_EMU) || \
    defined(SENTAI_SIM) || defined(SENTAI_EMU)
  #define SENTAI_PREP_HAVE_TPU_RGB 1
#else
  #define SENTAI_PREP_HAVE_TPU_RGB 0
#endif

static uint8_t s_buf_gray_native[2][GRAY_NATIVE_W * GRAY_NATIVE_H] SENTAI_PREP_BSS;
static uint8_t s_buf_rgb_64     [2][RGB_64_W * RGB_64_H * 3]       SENTAI_PREP_BSS;
static uint8_t s_buf_gray_64    [2][GRAY_64_W * GRAY_64_H]         SENTAI_PREP_BSS;
#if SENTAI_PREP_HAVE_TPU_RGB
static uint8_t s_buf_tpu_rgb    [TPU_RGB_W * TPU_RGB_H * 3]        SENTAI_PREP_BSS;
#endif
static uint8_t s_buf_flow_gray  [2][FLOW_GRAY_W * FLOW_GRAY_H]     SENTAI_PREP_BSS;

static uint8_t* const s_buf[SENTAI_PREP_SLOT_COUNT][2] = {
    [SENTAI_PREP_SLOT_GRAY_NATIVE]     = { s_buf_gray_native[0], s_buf_gray_native[1] },
    [SENTAI_PREP_SLOT_RGB_64]          = { s_buf_rgb_64[0],      s_buf_rgb_64[1]      },
    [SENTAI_PREP_SLOT_GRAY_64]         = { s_buf_gray_64[0],     s_buf_gray_64[1]     },
#if SENTAI_PREP_HAVE_TPU_RGB
    [SENTAI_PREP_SLOT_TPU_RGB]         = { s_buf_tpu_rgb,        s_buf_tpu_rgb        },
#else
    [SENTAI_PREP_SLOT_TPU_RGB]         = { nullptr,              nullptr              },
#endif
    [SENTAI_PREP_SLOT_FLOW_GRAY_80x60] = { s_buf_flow_gray[0],   s_buf_flow_gray[1]   },
};

// =========================================================================
// Module-wide counters.
// =========================================================================
static uint32_t s_frames_total      = 0;
static uint32_t s_frames_with_aux   = 0;
static uint32_t s_producer_overruns = 0;
#if !defined(SENTAI_PLATFORM_SIM)
static StaticSemaphore_t s_update_sem_buf[SENTAI_PREP_SLOT_COUNT];
static SemaphoreHandle_t s_update_sem[SENTAI_PREP_SLOT_COUNT];
#endif

// Bitmask: bit i = SERR_PREP_TORN_READ was already logged for slot i
// in this session.  Defined here (before init/reset functions that
// touch it) so file order doesn't bite.  Reset by init/reset_stats.
static uint8_t  s_torn_logged       = 0;

// =========================================================================
// Helpers
// =========================================================================
static int slot_id_ok(sentai_prep_slot_id_t id) {
    return (id >= 0) && (id < SENTAI_PREP_SLOT_COUNT);
}

#if !defined(SENTAI_PLATFORM_SIM)
static SemaphoreHandle_t slot_update_sem(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return NULL;
    if (!s_update_sem[id]) {
        s_update_sem[id] = xSemaphoreCreateBinaryStatic(&s_update_sem_buf[id]);
    }
    return s_update_sem[id];
}

static void publish_slot_update(sentai_prep_slot_id_t id) {
    SemaphoreHandle_t sem = slot_update_sem(id);
    if (sem) {
        xSemaphoreGive(sem);
    }
}
#else
static void publish_slot_update(sentai_prep_slot_id_t id) {
    (void)id;
}
#endif

// =========================================================================
// Public API
// =========================================================================

extern "C" void sentai_prep_init(void) {
    memset(s_state, 0, sizeof(s_state));
    for (int i = 0; i < SENTAI_PREP_SLOT_COUNT; ++i) {
        s_state[i].frame_div = 1;     // default = every frame
#if !defined(SENTAI_PLATFORM_SIM)
        (void)slot_update_sem((sentai_prep_slot_id_t)i);
        while (s_update_sem[i] && xSemaphoreTake(s_update_sem[i], 0) == pdTRUE) {
        }
#endif
    }
    s_frames_total      = 0;
    s_frames_with_aux   = 0;
    s_producer_overruns = 0;
    s_torn_logged       = 0;
}

extern "C" int sentai_prep_slot_enable(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) { SERR_LOG(SERR_PREP_BAD_SLOT, (uint32_t)id); return -1; }
    if (!s_buf[id][0]) return -1;
    // uint8 saturates at 255; bound the refcount to detect rogue callers.
    if (s_state[id].refcount < 255) {
        s_state[id].refcount++;
    } else {
        // Log once per saturation hit (M4 — silent saturation gone).
        SERR_LOG(SERR_PREP_REFCOUNT_SAT, (uint32_t)id);
    }
    return (int)s_state[id].refcount;
}

extern "C" int sentai_prep_slot_disable(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return -1;
    if (s_state[id].refcount > 0) s_state[id].refcount--;
    return (int)s_state[id].refcount;
}

extern "C" int sentai_prep_slot_is_enabled(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return 0;
    return s_state[id].refcount > 0 ? 1 : 0;
}

extern "C" int sentai_prep_slot_get(sentai_prep_slot_id_t id,
                                     const uint8_t** out_buf,
                                     int* out_w, int* out_h,
                                     uint32_t* out_seq) {
    if (!slot_id_ok(id) || !out_buf || !out_w || !out_h) return -1;
    if (s_state[id].refcount == 0) return -1;
    const uint32_t seq = __atomic_load_n(&s_state[id].seq, __ATOMIC_ACQUIRE);
    if (seq == 0u) return -1;   // never produced yet
    const uint8_t idx = (uint8_t)(seq & 1u);
    uint8_t* buf = s_buf[id][idx];
    if (!buf) return -1;
    *out_buf = buf;
    *out_w   = s_state[id].cur_w[idx];
    *out_h   = s_state[id].cur_h[idx];
    if (out_seq) *out_seq = seq;
    return 0;
}

// ---- Ping-pong + seqlock atomic read protocol ----
//
// Active slots have two 64-byte-aligned banks [0] and [1].  Bank (seq & 1u)
// holds the latest committed frame; _begin_write() hands out ((seq + 1u) & 1u)
// and publishes wr_seq = seq + 1u + DMB before pixel writes begin.  A consumer
// reading bank (ticket & 1u) sees zero tearing across a full producer frame
// (wr_seq == ticket + 1 writes the OTHER bank); overrun occurs only if the
// producer starts a second frame (wr_seq - ticket >= 2) while the consumer is
// still reading the first bank.

extern "C" int sentai_prep_slot_begin_read(sentai_prep_slot_id_t id,
                                            const uint8_t** out_buf,
                                            int* out_w, int* out_h,
                                            uint32_t* out_ticket) {
    if (!slot_id_ok(id) || !out_buf || !out_w || !out_h || !out_ticket) return -1;
    if (s_state[id].refcount == 0) return -1;
    const uint32_t seq = __atomic_load_n(&s_state[id].seq, __ATOMIC_ACQUIRE);
    if (seq == 0u) return -1;
    const uint8_t idx = (uint8_t)(seq & 1u);
    uint8_t* buf = s_buf[id][idx];
    if (!buf) return -1;
    *out_buf    = buf;
    *out_w      = s_state[id].cur_w[idx];
    *out_h      = s_state[id].cur_h[idx];
    *out_ticket = seq;
    // Ensure subsequent buffer reads happen-after this seq snapshot.
    SENTAI_PREP_DMB();
    return 0;
}

extern "C" int sentai_prep_slot_end_read(sentai_prep_slot_id_t id,
                                          uint32_t ticket) {
    if (!slot_id_ok(id)) return 0;
    SENTAI_PREP_DMB();
    const uint32_t wr_seq = __atomic_load_n(&s_state[id].wr_seq, __ATOMIC_ACQUIRE);
    const uint32_t max_delta = (s_buf[id][0] != s_buf[id][1]) ? 2u : 1u;
    if ((wr_seq - ticket) < max_delta) return 1;   // bank untouched — no torn read

    // Torn: producer lapped into this bank during consume window.
    s_producer_overruns++;
    const uint8_t bit = (uint8_t)(1u << (int)id);
    if (!(s_torn_logged & bit)) {
        s_torn_logged = (uint8_t)(s_torn_logged | bit);
        SERR_LOG(SERR_PREP_TORN_READ, (uint32_t)id);
    }
    return 0;
}

extern "C" int sentai_prep_slot_set_div(sentai_prep_slot_id_t id, int n) {
    if (!slot_id_ok(id)) return -1;
    if (n < 1) n = 1;
    if (n > 255) n = 255;
    s_state[id].frame_div    = (uint8_t)n;
    s_state[id].frame_counter = 0;
    return 0;
}

// =========================================================================
// Producer-side API
// =========================================================================

extern "C" uint8_t* sentai_prep_slot_begin_write(sentai_prep_slot_id_t id,
                                                  int* out_w, int* out_h) {
    if (!slot_id_ok(id))          return nullptr;
    if (s_state[id].refcount == 0) return nullptr;
    const uint32_t next_seq = s_state[id].seq + 1u;
    const uint8_t wr = (uint8_t)(next_seq & 1u);
    uint8_t* buf = s_buf[id][wr];
    if (!buf) return nullptr;
    s_state[id].wr_idx = wr;
    __atomic_store_n(&s_state[id].wr_seq, next_seq, __ATOMIC_RELEASE);
    SENTAI_PREP_DMB();
    if (out_w) *out_w = s_desc[id].max_w;
    if (out_h) *out_h = s_desc[id].max_h;
    return buf;
}

extern "C" void sentai_prep_slot_commit(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return;
    const uint8_t wr = s_state[id].wr_idx & 1u;
    // Record produced dims (today always max_w/h; a future producer
    // could shrink for an ROI write).
    s_state[id].cur_w[wr] = s_desc[id].max_w;
    s_state[id].cur_h[wr] = s_desc[id].max_h;
    SENTAI_PREP_DMB();
    __atomic_store_n(&s_state[id].pub_idx, wr, __ATOMIC_RELEASE);
    __atomic_store_n(&s_state[id].seq, s_state[id].seq + 1u, __ATOMIC_RELEASE);
    publish_slot_update(id);
}

extern "C" void sentai_prep_slot_commit_dims(sentai_prep_slot_id_t id,
                                             int w, int h) {
    if (!slot_id_ok(id)) return;
    if (w <= 0 || h <= 0 || w > s_desc[id].max_w || h > s_desc[id].max_h) {
        SERR_LOG(SERR_PREP_BAD_SLOT, (uint32_t)id);
        return;
    }
    const uint8_t wr = s_state[id].wr_idx & 1u;
    s_state[id].cur_w[wr] = w;
    s_state[id].cur_h[wr] = h;
    SENTAI_PREP_DMB();
    __atomic_store_n(&s_state[id].pub_idx, wr, __ATOMIC_RELEASE);
    __atomic_store_n(&s_state[id].seq, s_state[id].seq + 1u, __ATOMIC_RELEASE);
    publish_slot_update(id);
}

extern "C" int sentai_prep_slot_wait_update(sentai_prep_slot_id_t id,
                                             uint32_t last_seq,
                                             int timeout_ms,
                                             uint32_t* out_seq) {
    if (!slot_id_ok(id)) return -1;
#if defined(SENTAI_PLATFORM_SIM)
    const TickType_t start = xTaskGetTickCount();
    const TickType_t total = (timeout_ms < 0) ? portMAX_DELAY :
                             pdMS_TO_TICKS((uint32_t)timeout_ms);
    for (;;) {
        const uint32_t seq = s_state[id].seq;
        if (seq != 0 && seq != last_seq) {
            if (out_seq) *out_seq = seq;
            return 0;
        }
        if (timeout_ms == 0) return -2;
        if (timeout_ms >= 0 && (xTaskGetTickCount() - start) >= total) {
            return -2;
        }
        taskYIELD();
    }
#else
    SemaphoreHandle_t sem = slot_update_sem(id);
    if (!sem) return -1;

    const TickType_t start = xTaskGetTickCount();
    TickType_t wait_ticks = (timeout_ms < 0) ? portMAX_DELAY :
                            pdMS_TO_TICKS((uint32_t)timeout_ms);
    for (;;) {
        const uint32_t seq = s_state[id].seq;
        if (seq != 0 && seq != last_seq) {
            if (out_seq) *out_seq = seq;
            return 0;
        }
        if (xSemaphoreTake(sem, wait_ticks) != pdTRUE) {
            return -2;
        }
        if (timeout_ms < 0) {
            wait_ticks = portMAX_DELAY;
            continue;
        }
        const TickType_t elapsed = xTaskGetTickCount() - start;
        const TickType_t total = pdMS_TO_TICKS((uint32_t)timeout_ms);
        if (elapsed >= total) {
            return -2;
        }
        wait_ticks = total - elapsed;
    }
#endif
}

extern "C" uint32_t sentai_prep_tick_frame(void) {
    s_frames_total++;
    uint32_t will_fire = 0;
    int any = 0;
    for (int i = 0; i < SENTAI_PREP_SLOT_COUNT; ++i) {
        if (s_state[i].refcount == 0) continue;
        uint8_t div = s_state[i].frame_div;
        if (div == 0) div = 1;
        if (++s_state[i].frame_counter >= div) {
            s_state[i].frame_counter = 0;
            will_fire |= (1u << i);
            any = 1;
        }
    }
    if (any) s_frames_with_aux++;
    return will_fire;
}

extern "C" void sentai_prep_get_stats(sentai_prep_stats_t* out) {
    if (!out) return;
    out->frames_total      = s_frames_total;
    out->frames_with_aux   = s_frames_with_aux;
    out->producer_overruns = s_producer_overruns;
    for (int i = 0; i < SENTAI_PREP_SLOT_COUNT; ++i) {
        out->slot_refcount[i] = s_state[i].refcount;
        out->slot_seq[i]      = s_state[i].seq;
    }
}

extern "C" void sentai_prep_reset_stats(void) {
    s_frames_total      = 0;
    s_frames_with_aux   = 0;
    s_producer_overruns = 0;
    s_torn_logged       = 0;
    // Note: do NOT reset per-slot seq — consumers track monotonic seq.
}

extern "C" sentai_prep_fmt_t sentai_prep_slot_fmt(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return SENTAI_PREP_FMT_Y8;
    return s_desc[id].fmt;
}
extern "C" int sentai_prep_slot_max_w(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return 0;
    return s_desc[id].max_w;
}
extern "C" int sentai_prep_slot_max_h(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return 0;
    return s_desc[id].max_h;
}
extern "C" int sentai_prep_slot_buf_size(sentai_prep_slot_id_t id) {
    if (!slot_id_ok(id)) return 0;
    return s_desc[id].buf_size;
}
