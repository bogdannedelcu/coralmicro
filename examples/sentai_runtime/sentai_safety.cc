// sentai_safety.cc — OP-S10-W12-T2 implementation.
//
// Pure state machine.  Does NOT call sentai_aruco_detect / read camera
// frames / run any per-pixel compute.  Receives upstream results via
// `on_aruco_result` (push from sentai_safety_task or any feeder).
//
// Threading: single-writer per check (the feeder; for ArUco that's
// sentai_safety_task).  Multi-reader from MP via snapshot/aborted/reason.
// All shared state guarded by `s_mu`; the abort flag is read via a
// single byte load (atomic on supported arches, racy but harmless
// elsewhere — readers always re-check reason under the mutex).
//
// All public symbols are extern "C" to match the .h.  No exceptions.

#include "sentai_safety.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#if defined(__arm__) && !defined(SENTAI_PLATFORM_SIM)
#  include "libs/base/timer.h"
#endif

#if defined(__ARM_ARCH) || defined(SENTAI_HAVE_FREERTOS)
#  include "FreeRTOS.h"
#  include "task.h"
#  include "semphr.h"
#  define SAFETY_HAVE_FREERTOS 1
#else
#  include <pthread.h>
#  include <time.h>
#  define SAFETY_HAVE_FREERTOS 0
#endif

// ============================================================================
// Locking & monotonic clock — bounded FreeRTOS mutex on ARM/RTOS, pthread on SIM.
// ============================================================================
namespace {

inline uint32_t safety_now_ms() {
#if defined(__arm__) && !defined(SENTAI_PLATFORM_SIM)
    return (uint32_t)(coralmicro::TimerMicros() / 1000ULL);
#elif SAFETY_HAVE_FREERTOS
    return (uint32_t)(xTaskGetTickCount() * (1000U / configTICK_RATE_HZ));
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000ULL + ts.tv_nsec / 1000000ULL);
#endif
}

#if SAFETY_HAVE_FREERTOS
static StaticSemaphore_t s_mu_buf;
static SemaphoreHandle_t s_mu = nullptr;
static constexpr uint32_t kSafetyMuTimeoutMs = 100;

inline void mu_init() {
    if (s_mu == nullptr) {
        taskENTER_CRITICAL();
        if (s_mu == nullptr) {
            s_mu = xSemaphoreCreateMutexStatic(&s_mu_buf);
        }
        taskEXIT_CRITICAL();
    }
}

struct MuGuard {
    bool locked = false;
    MuGuard() {
        mu_init();
        if (s_mu) {
            locked = (xSemaphoreTake(s_mu, pdMS_TO_TICKS(kSafetyMuTimeoutMs)) == pdTRUE);
        }
    }
    ~MuGuard() {
        if (locked && s_mu) xSemaphoreGive(s_mu);
    }
    bool ok() const { return locked; }
};
#else
static pthread_mutex_t s_mu = PTHREAD_MUTEX_INITIALIZER;
inline void mu_init() {}
struct MuGuard {
    bool locked = false;
    MuGuard()  { locked = (pthread_mutex_lock(&s_mu) == 0); }
    ~MuGuard() { if (locked) pthread_mutex_unlock(&s_mu); }
    bool ok() const { return locked; }
};
#endif

// ============================================================================
// Per-check state.
// ============================================================================
struct ArucoState {
    bool                                enabled          = false;
    sentai_safety_aruco_params_t        params           = {4, 1.0f};
    uint32_t                            last_push_t_ms   = 0;  // frame timestamp
    uint32_t                            last_feed_wall_ms= 0;  // monotonic wall clock (SAF-H1)
    uint32_t                            last_seq         = 0;
    int                                 last_n_dets      = 0;
    bool                                in_lt_streak     = false;
    uint32_t                            streak_start_ms  = 0;
    uint32_t                            n_frames         = 0;
    void reset() { *this = ArucoState{}; }
};

// (Future-stubbed checks — keep state structs minimal to reserve ABI.)
struct AltFloorState {
    bool enabled = false; sentai_safety_alt_floor_params_t p{};
    uint32_t last_push_t_ms = 0; void reset(){ *this = AltFloorState{}; }
};
struct EkfCeilState {
    bool enabled = false; sentai_safety_ekf_ceil_params_t p{};
    uint32_t last_push_t_ms = 0; void reset(){ *this = EkfCeilState{}; }
};
struct BatteryState {
    bool enabled = false; sentai_safety_battery_params_t p{};
    uint32_t last_push_t_ms = 0; void reset(){ *this = BatteryState{}; }
};
struct LinkState {
    bool enabled = false; sentai_safety_link_params_t p{};
    uint32_t last_push_t_ms = 0; void reset(){ *this = LinkState{}; }
};

struct Manager {
    bool                inited      = false;
    // ── Latched abort flag (sticky until clear()) ────────────────────
    volatile uint8_t    aborted     = 0;
    sentai_safety_check_t   abort_kind = SENTAI_SAFETY_CHK_NONE;
    uint32_t            abort_t_ms  = 0;
    char                reason[SENTAI_SAFETY_REASON_LEN] = {0};
    // ── Per-check state ──────────────────────────────────────────────
    ArucoState          aruco;
    AltFloorState       alt_floor;
    EkfCeilState        ekf_ceil;
    BatteryState        battery;
    LinkState           link;
    // ── Event ring ───────────────────────────────────────────────────
    sentai_safety_event_t evt[SENTAI_SAFETY_EVENTS_CAP] = {};
    uint32_t            evt_head    = 0;       // next write index
    uint32_t            evt_count   = 0;       // total writes (for ring math)
};
static Manager S;
// Static reader copy buffer for sentai_safety_reason() (SAF-H1: copied under lock).
static char s_reason_copy[SENTAI_SAFETY_REASON_LEN] = {0};

// ── Helpers (all called WITH s_mu held unless noted) ───────────────────
inline void log_event_(uint32_t now_ms, sentai_safety_check_t c,
                        sentai_safety_evkind_t kind,
                        const sentai_safety_event_t* tmpl) {
    sentai_safety_event_t& slot = S.evt[S.evt_head % SENTAI_SAFETY_EVENTS_CAP];
    slot.t_ms = now_ms;
    slot.check = static_cast<uint8_t>(c);
    slot.kind  = static_cast<uint8_t>(kind);
    slot._pad  = 0;
    if (tmpl) slot.d = tmpl->d; else memset(&slot.d, 0, sizeof(slot.d));
    ++S.evt_head;
    ++S.evt_count;
}

inline void latch_abort_(sentai_safety_check_t kind, uint32_t now_ms,
                          const char* msg) {
    if (S.aborted) return;   // sticky — first reason wins
    S.aborted    = 1;
    S.abort_kind = kind;
    S.abort_t_ms = now_ms;
    if (msg) {
        size_t n = strlen(msg);
        if (n >= sizeof(S.reason)) n = sizeof(S.reason) - 1;
        memcpy(S.reason, msg, n);
        S.reason[n] = 0;
    }
}

inline void set_active_mask_bit_(int* mask_out, sentai_safety_check_t c, bool v) {
    if (c <= 0 || c >= SENTAI_SAFETY_CHK__COUNT) return;
    if (v) *mask_out |= (1 << c); else *mask_out &= ~(1 << c);
}

inline uint8_t compute_active_mask_() {
    uint8_t m = 0;
    if (S.aruco.enabled)     m |= (1 << SENTAI_SAFETY_CHK_ARUCO);
    if (S.alt_floor.enabled) m |= (1 << SENTAI_SAFETY_CHK_ALT_FLOOR);
    if (S.ekf_ceil.enabled)  m |= (1 << SENTAI_SAFETY_CHK_EKF_CEIL);
    if (S.battery.enabled)   m |= (1 << SENTAI_SAFETY_CHK_BATTERY);
    if (S.link.enabled)      m |= (1 << SENTAI_SAFETY_CHK_LINK);
    return m;
}

}  // namespace

// ============================================================================
// Public API
// ============================================================================

extern "C" int sentai_safety_init(void) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    S = Manager{};
    S.inited = true;
    s_reason_copy[0] = '\0';
    return 0;
}

extern "C" int sentai_safety_clear(void) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    if (!S.inited) {
        S = Manager{};
        S.inited = true;
        s_reason_copy[0] = '\0';
        return 0;
    }
    // Preserve event-log audit by emitting CLEAR FIRST, then wipe.
    uint32_t now_ms = safety_now_ms();
    log_event_(now_ms, SENTAI_SAFETY_CHK_NONE, SENTAI_SAFETY_EV_CLEAR, nullptr);
    // Retain the CLEAR event in the ring for audit.
    sentai_safety_event_t  saved_evt[SENTAI_SAFETY_EVENTS_CAP];
    memcpy(saved_evt, S.evt, sizeof(saved_evt));
    uint32_t saved_head  = S.evt_head;
    uint32_t saved_count = S.evt_count;
    S = Manager{};
    S.inited = true;
    memcpy(S.evt, saved_evt, sizeof(saved_evt));
    S.evt_head  = saved_head;
    S.evt_count = saved_count;
    s_reason_copy[0] = '\0';
    return 0;
}

// ── enable / disable ───────────────────────────────────────────────────
extern "C" int sentai_safety_enable(sentai_safety_check_t check,
                                     const void* params) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    if (!S.inited) { S = Manager{}; S.inited = true; }
    const uint32_t wall_now = safety_now_ms();
    switch (check) {
    case SENTAI_SAFETY_CHK_ARUCO: {
        if (!params) return SENTAI_SAFETY_ERR_PARAMS;
        auto* p = static_cast<const sentai_safety_aruco_params_t*>(params);
        if (p->n_min < 1 || p->n_min > 16) return SENTAI_SAFETY_ERR_PARAMS;
        if (!(isfinite(p->max_loss_s)) || p->max_loss_s <= 0.f)
            return SENTAI_SAFETY_ERR_PARAMS;
        // Re-enable: overwrite params + reset streak, arm stale watchdog at enable()
        // (SAF-H1: stale watchdog is active from frame 0, not blind when last_t == 0).
        // Never touch the latched aborted flag — only clear() resets it.
        S.aruco.enabled           = true;
        S.aruco.params            = *p;
        S.aruco.last_seq          = 0;
        S.aruco.last_push_t_ms    = 0;
        S.aruco.last_feed_wall_ms = wall_now;
        S.aruco.last_n_dets       = 0;
        S.aruco.in_lt_streak      = false;
        S.aruco.streak_start_ms   = 0;
        log_event_(wall_now, SENTAI_SAFETY_CHK_ARUCO,
                    SENTAI_SAFETY_EV_ENABLE, nullptr);
        return SENTAI_SAFETY_OK;
    }
    // Reject unimplemented checks rather than returning fake OK (SAF-H1).
    case SENTAI_SAFETY_CHK_ALT_FLOOR:
    case SENTAI_SAFETY_CHK_EKF_CEIL:
    case SENTAI_SAFETY_CHK_BATTERY:
    case SENTAI_SAFETY_CHK_LINK:
        return SENTAI_SAFETY_ERR_STATE;
    default:
        return SENTAI_SAFETY_ERR_UNKNOWN;
    }
}

extern "C" int sentai_safety_disable(sentai_safety_check_t check) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    switch (check) {
    case SENTAI_SAFETY_CHK_ARUCO:     S.aruco.enabled     = false; break;
    case SENTAI_SAFETY_CHK_ALT_FLOOR: S.alt_floor.enabled = false; break;
    case SENTAI_SAFETY_CHK_EKF_CEIL:  S.ekf_ceil.enabled  = false; break;
    case SENTAI_SAFETY_CHK_BATTERY:   S.battery.enabled   = false; break;
    case SENTAI_SAFETY_CHK_LINK:      S.link.enabled      = false; break;
    default: return SENTAI_SAFETY_ERR_UNKNOWN;
    }
    log_event_(safety_now_ms(), check, SENTAI_SAFETY_EV_DISABLE, nullptr);
    return SENTAI_SAFETY_OK;
}

// ── PUSH endpoint: ArUco result ────────────────────────────────────────
extern "C" int sentai_safety_on_aruco_result(int n_dets,
                                              uint32_t frame_seq,
                                              uint32_t ts_ms) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    if (!S.inited || !S.aruco.enabled) return 0;
    if (n_dets < 0) n_dets = 0;
    // Idempotent: same frame_seq twice = ignore the duplicate.
    if (frame_seq != 0 && frame_seq == S.aruco.last_seq) return 0;
    S.aruco.last_seq          = frame_seq;
    S.aruco.last_push_t_ms    = ts_ms;
    S.aruco.last_feed_wall_ms = safety_now_ms();
    S.aruco.last_n_dets       = n_dets;
    S.aruco.n_frames++;
    const int n_min = S.aruco.params.n_min;
    const uint32_t max_loss_ms = static_cast<uint32_t>(
                                   S.aruco.params.max_loss_s * 1000.0f);
    if (n_dets < n_min) {
        if (!S.aruco.in_lt_streak) {
            S.aruco.in_lt_streak    = true;
            S.aruco.streak_start_ms = ts_ms;
            sentai_safety_event_t ev{};
            ev.d.aruco_lt.n_dets = n_dets;
            ev.d.aruco_lt.n_min  = n_min;
            log_event_(ts_ms, SENTAI_SAFETY_CHK_ARUCO,
                        SENTAI_SAFETY_EV_LT_N_MIN, &ev);
        } else {
            uint32_t streak_ms = (ts_ms >= S.aruco.streak_start_ms)
                                  ? (ts_ms - S.aruco.streak_start_ms) : 0;
            if (streak_ms >= max_loss_ms && !S.aborted) {
                sentai_safety_event_t ev{};
                ev.d.aruco_abort.streak_ms = streak_ms;
                ev.d.aruco_abort.n_dets    = n_dets;
                log_event_(ts_ms, SENTAI_SAFETY_CHK_ARUCO,
                            SENTAI_SAFETY_EV_ABORT, &ev);
                char msg[SENTAI_SAFETY_REASON_LEN];
                snprintf(msg, sizeof(msg),
                          "aruco: n_dets=%d < %d for %u ms >= %u ms",
                          n_dets, n_min,
                          static_cast<unsigned>(streak_ms),
                          static_cast<unsigned>(max_loss_ms));
                latch_abort_(SENTAI_SAFETY_CHK_ARUCO, ts_ms, msg);
            }
        }
    } else {
        // n_dets >= n_min -> reset streak (transient single-frame recovery is allowed
        // per operator policy in flowbaseline2-4markers-abort).
        if (S.aruco.in_lt_streak) {
            uint32_t streak_ms = (ts_ms >= S.aruco.streak_start_ms)
                                  ? (ts_ms - S.aruco.streak_start_ms) : 0;
            sentai_safety_event_t ev{};
            ev.d.aruco_recover.prev_streak_ms = streak_ms;
            log_event_(ts_ms, SENTAI_SAFETY_CHK_ARUCO,
                        SENTAI_SAFETY_EV_RECOVER, &ev);
        }
        S.aruco.in_lt_streak    = false;
        S.aruco.streak_start_ms = 0;
    }
    return 0;
}

// ── Future-stub push endpoints (T-future implementation) ───────────────
extern "C" int sentai_safety_on_alt_pose(float z_pnp_m, uint32_t ts_ms) {
    (void)z_pnp_m; (void)ts_ms;
    return SENTAI_SAFETY_ERR_STATE;
}
extern "C" int sentai_safety_on_ekf_state(float ekf_z_m, uint32_t ts_ms) {
    (void)ekf_z_m; (void)ts_ms;
    return SENTAI_SAFETY_ERR_STATE;
}
extern "C" int sentai_safety_on_battery(float v_batt_v, uint32_t ts_ms) {
    (void)v_batt_v; (void)ts_ms;
    return SENTAI_SAFETY_ERR_STATE;
}
extern "C" int sentai_safety_on_link_keepalive(uint32_t ts_ms) {
    (void)ts_ms;
    return SENTAI_SAFETY_ERR_STATE;
}

// ── Tick: stale-feed watchdog ──────────────────────────────────────────
// Unlocked helper (caller holds s_mu).
static void tick_locked_(uint32_t now_ms) {
    if (!S.inited || S.aborted) return;
    const uint32_t stale_ms = static_cast<uint32_t>(
                                SENTAI_SAFETY_STALE_TIMEOUT_S * 1000.0f);
    if (S.aruco.enabled) {
        // Stale timer is armed at enable() via last_feed_wall_ms (never skipped
        // on frame 0) and refreshed on every on_aruco_result() push (SAF-H1).
        uint32_t silent_ms = (now_ms >= S.aruco.last_feed_wall_ms)
                              ? (now_ms - S.aruco.last_feed_wall_ms) : 0;
        if (silent_ms >= stale_ms) {
            sentai_safety_event_t ev{};
            ev.d.stale.silent_ms = silent_ms;
            log_event_(now_ms, SENTAI_SAFETY_CHK_ARUCO,
                        SENTAI_SAFETY_EV_STALE, &ev);
            char msg[SENTAI_SAFETY_REASON_LEN];
            snprintf(msg, sizeof(msg),
                      "aruco: feeder silent for %u ms (>= %u ms timeout)",
                      static_cast<unsigned>(silent_ms),
                      static_cast<unsigned>(stale_ms));
            latch_abort_(SENTAI_SAFETY_CHK_ARUCO, now_ms, msg);
        }
    }
}

extern "C" int sentai_safety_tick(uint32_t now_ms) {
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    tick_locked_(now_ms);
    return 0;
}

// ── Read-side ──────────────────────────────────────────────────────────
extern "C" int sentai_safety_snapshot(sentai_safety_snapshot_t* out) {
    if (!out) return SENTAI_SAFETY_ERR_PARAMS;
    MuGuard g;
    if (!g.ok()) return SENTAI_SAFETY_ERR_STATE;
    tick_locked_(safety_now_ms());
    memset(out, 0, sizeof(*out));
    out->aborted     = S.aborted;
    out->active_mask = compute_active_mask_();
    out->abort_kind  = static_cast<uint8_t>(S.abort_kind);
    out->abort_t_ms  = S.abort_t_ms;
    size_t n = strlen(S.reason);
    if (n >= sizeof(out->reason)) n = sizeof(out->reason) - 1;
    memcpy(out->reason, S.reason, n);
    out->reason[n] = 0;
    out->aruco_last_n_dets        = S.aruco.last_n_dets;
    out->aruco_last_push_t_ms     = S.aruco.last_push_t_ms;
    out->aruco_n_frames_processed = S.aruco.n_frames;
    if (S.aruco.in_lt_streak && S.aruco.last_push_t_ms >= S.aruco.streak_start_ms) {
        out->aruco_streak_ms = S.aruco.last_push_t_ms - S.aruco.streak_start_ms;
    } else {
        out->aruco_streak_ms = 0;
    }
    return 0;
}

extern "C" int sentai_safety_is_aborted(void) {
    // Tick stale-feed watchdog here so SafetyTask death is caught by callers
    // polling aborted() even without an external supervisor tick (SAF-H1).
    if (!S.aborted) {
        MuGuard g;
        if (g.ok()) {
            tick_locked_(safety_now_ms());
        }
    }
    return S.aborted ? 1 : 0;
}

extern "C" const char* sentai_safety_reason(void) {
    // Copy under bounded mutex into static reader buffer to eliminate data race (SAF-H1).
    MuGuard g;
    if (g.ok()) {
        tick_locked_(safety_now_ms());
        size_t n = strnlen(S.reason, sizeof(S.reason) - 1);
        memcpy(s_reason_copy, S.reason, n);
        s_reason_copy[n] = '\0';
    }
    return s_reason_copy;
}

extern "C" int sentai_safety_get_events(sentai_safety_event_t* out, int cap) {
    if (!out || cap <= 0) return 0;
    MuGuard g;
    if (!g.ok()) return 0;
    int n_avail = (S.evt_count < SENTAI_SAFETY_EVENTS_CAP)
                  ? static_cast<int>(S.evt_count)
                  : SENTAI_SAFETY_EVENTS_CAP;
    int n_emit = (n_avail < cap) ? n_avail : cap;
    // Emit oldest-first.  Oldest index = (evt_head - n_avail) mod cap.
    uint32_t start = (S.evt_head + SENTAI_SAFETY_EVENTS_CAP - n_avail)
                      % SENTAI_SAFETY_EVENTS_CAP;
    for (int i = 0; i < n_emit; ++i) {
        uint32_t idx = (start + i) % SENTAI_SAFETY_EVENTS_CAP;
        out[i] = S.evt[idx];
    }
    return n_emit;
}
