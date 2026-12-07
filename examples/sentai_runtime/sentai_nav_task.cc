// sentai_nav_task.cc -- Native C++ 20 Hz Deterministic Offboard Flight Controller (NavTask, P0)
// Priority tskIDLE_PRIORITY + 3 (above GeomTask +2 and MicroPython) -> ZERO OFFBOARD failsafes!

#include "sentai_nav.h"
#include "sentai_link.h"
#include "sentai_geom.h"

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.28318530f;
constexpr int32_t kNavPoseMaxAgeMs = 500;
constexpr int kNavGeomLockMissLimit = 3;

inline float clampf(float v, float lo, float hi) {
    if (isnan(v)) return lo;
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
inline float wrap_pi(float a) {
    if (!isfinite(a)) return 0.0f;
    return remainderf(a, kTwoPi);
}
inline uint32_t now_ms(void) { return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS); }

inline bool pose_is_valid_fresh(const sentai_link_pose_t& p, uint32_t t_now) {
    if (p.t_ms == 0u) return false;
    int32_t age_ms = static_cast<int32_t>(t_now - p.t_ms);
    if (age_ms < 0) age_ms = 0;  // clamp against tick-order skew
    if (age_ms > kNavPoseMaxAgeMs) return false;
    return isfinite(p.x) && isfinite(p.y) && isfinite(p.z) && isfinite(p.yaw);
}

static volatile uint32_t s_tx_err_cnt = 0;

// PX4 MAVLink helpers (direct C++, zero Python latency; checked returns)
inline bool px4_mode_loiter(void) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        int rc = sentai_link_send_command_long(1, 1, 176, 0, 1.0f, 4.0f, 3.0f, 0, 0, 0, 0);
        if (rc >= 0) return true;
        s_tx_err_cnt = s_tx_err_cnt + 1u;
        if (attempt < 2) vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}
inline bool px4_mode_offboard(void) {
    int rc = sentai_link_send_command_long(1, 1, 176, 0, 1.0f, 6.0f, 0.0f, 0, 0, 0, 0);
    if (rc < 0) {
        s_tx_err_cnt = s_tx_err_cnt + 1u;
        return false;
    }
    return true;
}
inline bool px4_sp_ned(float x, float y, float z, float yaw) {
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || !isfinite(yaw)) {
        s_tx_err_cnt = s_tx_err_cnt + 1u;
        return false;
    }
    int rc = sentai_link_send_position_target_local_ned(1, 1, 1, 0x0BF8, x, y, z, 0, 0, 0, yaw, 0);
    if (rc < 0) {
        s_tx_err_cnt = s_tx_err_cnt + 1u;
        return false;
    }
    return true;
}

// Static RTOS storage in .sdram_bss
constexpr unsigned kNavStackWords = configMINIMAL_STACK_SIZE * 32;
static StaticTask_t      s_nav_tcb;
static StackType_t       s_nav_stack[kNavStackWords];
static TaskHandle_t      s_nav_task = nullptr;
static StaticSemaphore_t s_nav_mutex_buf;
static SemaphoreHandle_t s_nav_mutex = nullptr;
static StaticSemaphore_t s_nav_exit_buf;
static SemaphoreHandle_t s_nav_exit_sem = nullptr;

static volatile bool     s_running = false;
static volatile bool     s_task_active = false;

// Tunable controller config (mirrors main.py P)
struct NavCfg {
    float spd = 2.4f;
    float v_dn = 1.4f;
    float fwd_deg = 38.0f;
    float rel_deg = 20.0f;
    float micro_m = 1.5f;
    float micro_v = 0.45f;
    int   obs_stop = 1;
    float obs_look_m = 8.5f;
    float wd_s = 0.0f;
};
static NavCfg s_cfg;

// Active maneuver state (protected by s_nav_mutex)
constexpr int kMaxWps = 16;
struct NavState {
    int state = NAV_STATE_IDLE;
    int mode = NAV_MODE_IDLE;
    int obs_guard = 0;
    uint32_t t0_ms = 0;
    uint32_t timeout_ms = 60000;
    int offb_engage_cnt = 0;
    uint32_t last_offb_retry_ms = 0;

    // Waypoints
    float wps[kMaxWps][3];
    int wp_n = 0;
    int wp_i = 0;
    float spd0 = 2.4f;
    float spd_rest = 1.4f;

    // Yaw & Helix params
    float tyaw = 0.0f;
    float hx = 0.0f, hy = 0.0f, alt1 = 12.0f, alt2 = 30.0f, dur_s = 28.0f, y0 = 0.0f;
    int n_turns = 3;

    // ForwardFlightGuard carrot state
    float unyawed = 0.0f;
    bool aligning = false;
    float hold_x = 0.0f, hold_y = 0.0f, hold_yaw = 0.0f;
    float cx = 0.0f, cy = 0.0f, cz = 0.0f, cyaw = 0.0f;
    float dist_xy = 0.0f, dist_z = 0.0f;

    // Forward velocity audit
    int fwd_ok = 0, fwd_tot = 0;
    float max_bk = 0.0f;

    // 3D Hazard trigger snapshot
    int haz_hit = 0;
    float haz_d = 0.0f, haz_z0 = 0.0f, haz_z1 = 0.0f;
    int geom_lock_miss = 0;
};
static NavState s_st;

void ensure_primitives(void) {
    taskENTER_CRITICAL();
    if (!s_nav_mutex) s_nav_mutex = xSemaphoreCreateMutexStatic(&s_nav_mutex_buf);
    if (!s_nav_exit_sem) s_nav_exit_sem = xSemaphoreCreateBinaryStatic(&s_nav_exit_buf);
    taskEXIT_CRITICAL();
}

void reset_carrot_locked(const sentai_link_pose_t& p, uint32_t t_now) {
    s_st.t0_ms = t_now;
    s_st.offb_engage_cnt = 0;
    s_st.last_offb_retry_ms = 0;
    s_st.aligning = false;
    s_st.unyawed = 0.0f;
    s_st.hold_x = p.x; s_st.hold_y = p.y; s_st.hold_yaw = p.yaw;
    s_st.cx = p.x; s_st.cy = p.y; s_st.cz = p.z; s_st.cyaw = p.yaw;
    s_st.fwd_ok = s_st.fwd_tot = 0;
    s_st.max_bk = 0.0f;
    s_st.haz_hit = 0;
    s_st.haz_d = s_st.haz_z0 = s_st.haz_z1 = 0.0f;
    s_st.geom_lock_miss = 0;
}

void new_leg_locked(const sentai_link_pose_t& p) {
    s_st.aligning = false;
    s_st.unyawed = 0.0f;
    s_st.hold_x = p.x; s_st.hold_y = p.y; s_st.hold_yaw = p.yaw;
}

void audit_vel_locked(const sentai_link_pose_t& p) {
    float vh = sqrtf(p.vx * p.vx + p.vy * p.vy);
    if (vh > 0.35f) {
        float vf = p.vx * cosf(p.yaw) + p.vy * sinf(p.yaw);
        s_st.fwd_tot++;
        if (vf >= 0.0f) s_st.fwd_ok++;
        else if (-vf > s_st.max_bk) s_st.max_bk = -vf;
    }
}

void engage_offb_locked(const sentai_link_pose_t& p, uint32_t t_now) {
    uint32_t dt = t_now - s_st.t0_ms;
    if (dt >= 500u && s_st.offb_engage_cnt == 0 &&
        (s_st.last_offb_retry_ms == 0 || (t_now - s_st.last_offb_retry_ms) >= 500u)) {
        if (px4_mode_offboard()) s_st.offb_engage_cnt = 1;
        s_st.last_offb_retry_ms = t_now;
    } else if (dt >= 1100u && s_st.offb_engage_cnt == 1 &&
               (t_now - s_st.last_offb_retry_ms) >= 500u) {
        if (px4_mode_offboard()) s_st.offb_engage_cnt = 2;
        s_st.last_offb_retry_ms = t_now;
    } else if (dt >= 3000u && (t_now - s_st.last_offb_retry_ms) >= 2500u &&
               (fabsf(p.vx) + fabsf(p.vy) + fabsf(p.vz)) < 0.25f) {
        (void)px4_mode_offboard();
        s_st.last_offb_retry_ms = t_now;
    }
}

// One 20 Hz ForwardFlightGuard step (dt_s ~ 0.05s) -> returns true when waypoint reached
bool step_fwd_guard_locked(const sentai_link_pose_t& p, uint32_t t_now, float dt_s,
                           float tx, float ty, float tz, float v_xy, float v_z) {
    engage_offb_locked(p, t_now);
    audit_vel_locked(p);

    float dz = tz - s_st.cz;
    float max_dz = v_z * dt_s;
    s_st.cz = (fabsf(dz) <= max_dz) ? tz : (s_st.cz + ((dz > 0.0f) ? max_dz : -max_dz));
    s_st.cz = clampf(s_st.cz, p.z - 2.5f, p.z + 2.5f);

    float dx = tx - p.x, dy = ty - p.y;
    float dxy = sqrtf(dx * dx + dy * dy);
    float d_z = fabsf(tz - p.z);
    s_st.dist_xy = dxy;
    s_st.dist_z = d_z;

    if ((t_now - s_st.t0_ms) < 550u) {
        px4_sp_ned(s_st.hold_x, s_st.hold_y, s_st.cz, s_st.hold_yaw);
        return false;
    }
    if (dxy <= 0.85f && d_z <= 0.85f) {
        px4_sp_ned(tx, ty, tz, s_st.cyaw);
        return true;
    }

    float micro_lim = s_cfg.micro_m;
    if (dxy <= micro_lim && (s_st.unyawed + dxy) <= micro_lim) {
        float spd = (v_xy < s_cfg.micro_v) ? v_xy : s_cfg.micro_v;
        float step = spd * dt_s;
        if (step > dxy) step = dxy;
        if (dxy > 0.05f) {
            float mv = (step > 0.25f) ? step : 0.25f;
            if (mv > dxy) mv = dxy;
            s_st.cx = p.x + (dx / dxy) * mv;
            s_st.cy = p.y + (dy / dxy) * mv;
            s_st.unyawed += step;
        }
        s_st.cyaw = s_st.hold_yaw;
        px4_sp_ned(s_st.cx, s_st.cy, s_st.cz, s_st.cyaw);
        return (dxy <= 0.85f && d_z <= 0.85f);
    }

    float bearing = atan2f(dy, dx);
    float yerr = fabsf(wrap_pi(bearing - p.yaw));
    float trig_rad = s_cfg.fwd_deg * (kPi / 180.0f);
    float rel_rad = s_cfg.rel_deg * (kPi / 180.0f);
    if (!s_st.aligning && yerr > trig_rad) {
        s_st.aligning = true;
        s_st.hold_x = p.x; s_st.hold_y = p.y;
        char ev[50];
        snprintf(ev, sizeof(ev), "#0 EVT yaw_align err=%d", static_cast<int>(yerr * 180.0f / kPi));
        sentai_link_say_async(ev, 6, 1);
    } else if (s_st.aligning && yerr <= rel_rad) {
        s_st.aligning = false;
        s_st.unyawed = 0.0f;
        s_st.cx = p.x; s_st.cy = p.y;
    }

    if (s_st.aligning) {
        s_st.cyaw = bearing;
        px4_sp_ned(s_st.hold_x, s_st.hold_y, s_st.cz, s_st.cyaw);
        return false;
    }

    s_st.unyawed = 0.0f;
    s_st.hold_yaw = s_st.cyaw = bearing;
    float cdx = tx - s_st.cx, cdy = ty - s_st.cy;
    float cd = sqrtf(cdx * cdx + cdy * cdy);
    float step = v_xy * dt_s;
    if (cd <= step) {
        s_st.cx = tx; s_st.cy = ty;
    } else if (cd > 0.01f) {
        s_st.cx += (cdx / cd) * step;
        s_st.cy += (cdy / cd) * step;
    }
    float ldx = s_st.cx - p.x, ldy = s_st.cy - p.y;
    float ld = sqrtf(ldx * ldx + ldy * ldy);
    if (ld > 2.4f) {
        s_st.cx = p.x + (ldx / ld) * 2.4f;
        s_st.cy = p.y + (ldy / ld) * 2.4f;
    }
    px4_sp_ned(s_st.cx, s_st.cy, s_st.cz, s_st.cyaw);
    return (dxy <= 0.85f && d_z <= 0.85f);
}

void nav_task_fn(void* /*param*/) {
    s_task_active = true;
    uint32_t last_t = now_ms();
    printf("[nav] NavTask started (20 Hz)\r\n");

    while (s_running) {
        uint32_t t_now = now_ms();
        float dt_s = clampf(static_cast<float>(t_now - last_t) / 1000.0f, 0.02f, 0.15f);
        last_t = t_now;

        sentai_link_pose_t p;
        bool raw_pose = (sentai_link_get_pose(&p) != 0);
        bool have_pose = raw_pose && pose_is_valid_fresh(p, t_now);

        if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (s_st.state == NAV_STATE_ACTIVE) {
                bool hold_this_tick = false;

                // 1. C++ GCS link-loss watchdog (runs even if pose is stale!)
                if (raw_pose && s_cfg.wd_s > 0.0f && p.gcs_rx_ms > 0 &&
                    (t_now - p.gcs_rx_ms) > static_cast<uint32_t>(s_cfg.wd_s * 1000.0f)) {
                    (void)px4_mode_loiter();
                    s_st.state = NAV_STATE_WD_HOLD;
                    s_st.mode = NAV_MODE_IDLE;
                    sentai_link_say_async("#0 EVT wd_hold", 4, 2);
                }
                // 2. Maneuver timeout (runs even if pose is stale!)
                else if ((t_now - s_st.t0_ms) > s_st.timeout_ms) {
                    (void)px4_mode_loiter();
                    s_st.state = NAV_STATE_TIMEOUT;
                    s_st.mode = NAV_MODE_IDLE;
                }
                // 3. Pose loss / staleness safe-state transition (never fly blind on frozen pose!)
                else if (!have_pose) {
                    (void)px4_mode_loiter();
                    s_st.state = NAV_STATE_WD_HOLD;
                    s_st.mode = NAV_MODE_IDLE;
                    sentai_link_say_async("#0 EVT pose_stale_hold", 4, 2);
                }
                // 4. Inline 20 Hz 3D voxel forward collision guard (true floating-box clearance!)
                else if (s_st.obs_guard && s_cfg.obs_stop && !s_st.aligning &&
                         (t_now - s_st.t0_ms) >= 800u &&
                         (s_st.mode == NAV_MODE_GOTO || s_st.mode == NAV_MODE_WAYPOINTS)) {
                    float alt = p.home_set ? -(p.z - p.home_z) : p.rel_alt;
                    float d = 0.0f, z0 = 0.0f, z1 = 0.0f;
                    int hit = 0;
                    if (sentai_geom_lock(15)) {
                        s_st.geom_lock_miss = 0;
                        hit = sentai_geom_fwd_hazard(p.x, p.y, alt, p.yaw, s_cfg.obs_look_m, 2.6f, &d, &z0, &z1);
                        sentai_geom_unlock();
                    } else {
                        // Fail-safe on hazard-check lock timeout: hold position and brake to LOITER on repeats
                        s_st.geom_lock_miss++;
                        hold_this_tick = true;
                        if (s_st.geom_lock_miss >= kNavGeomLockMissLimit) {
                            (void)px4_mode_loiter();
                            s_st.state = NAV_STATE_HAZARD;
                            s_st.mode = NAV_MODE_IDLE;
                            sentai_link_say_async("#0 EVT geom_lock_hold", 4, 2);
                        } else {
                            (void)px4_sp_ned(p.x, p.y, s_st.cz, p.yaw);
                        }
                    }
                    if (hit) {
                        (void)px4_mode_loiter();
                        s_st.haz_hit = 1; s_st.haz_d = d; s_st.haz_z0 = z0; s_st.haz_z1 = z1;
                        s_st.state = NAV_STATE_HAZARD;
                        s_st.mode = NAV_MODE_IDLE;
                        char msg[50];
                        snprintf(msg, sizeof(msg), "#0 EVT fwd_obs d=%.1f z=%.0f-%.0f", d, z0, z1);
                        sentai_link_say_async(msg, 4, 2);
                    }
                }

                // 5. Execute active 20 Hz control mode
                if (s_st.state == NAV_STATE_ACTIVE && !hold_this_tick) {
                    float alt = p.home_set ? -(p.z - p.home_z) : p.rel_alt;
                    if (s_st.mode == NAV_MODE_GOTO) {
                        bool done = step_fwd_guard_locked(p, t_now, dt_s,
                                                          s_st.wps[0][0], s_st.wps[0][1], s_st.wps[0][2],
                                                          s_st.spd0, s_cfg.v_dn);
                        if (done) {
                            (void)px4_mode_loiter();
                            s_st.state = NAV_STATE_DONE;
                            s_st.mode = NAV_MODE_IDLE;
                        }
                    } else if (s_st.mode == NAV_MODE_WAYPOINTS) {
                        if (s_st.wp_i >= s_st.wp_n) {
                            (void)px4_mode_loiter();
                            s_st.state = NAV_STATE_DONE;
                            s_st.mode = NAV_MODE_IDLE;
                        } else {
                            float v_leg = (s_st.wp_i == 0) ? s_st.spd0 : s_st.spd_rest;
                            bool done = step_fwd_guard_locked(p, t_now, dt_s,
                                                              s_st.wps[s_st.wp_i][0],
                                                              s_st.wps[s_st.wp_i][1],
                                                              s_st.wps[s_st.wp_i][2],
                                                              v_leg, s_cfg.v_dn);
                            if (done) {
                                s_st.wp_i++;
                                new_leg_locked(p);
                                if (s_st.wp_i >= s_st.wp_n) {
                                    (void)px4_mode_loiter();
                                    s_st.state = NAV_STATE_DONE;
                                    s_st.mode = NAV_MODE_IDLE;
                                }
                            }
                        }
                    } else if (s_st.mode == NAV_MODE_YAW) {
                        engage_offb_locked(p, t_now);
                        (void)px4_sp_ned(s_st.wps[0][0], s_st.wps[0][1], s_st.wps[0][2], s_st.tyaw);
                        float yerr = fabsf(wrap_pi(s_st.tyaw - p.yaw));
                        s_st.dist_xy = 0.0f;
                        s_st.dist_z = fabsf(s_st.wps[0][2] - p.z);
                        if ((t_now - s_st.t0_ms) >= 700u && yerr <= 0.14f && s_st.dist_z <= 0.8f) {
                            (void)px4_mode_loiter();
                            s_st.state = NAV_STATE_DONE;
                            s_st.mode = NAV_MODE_IDLE;
                        }
                    } else if (s_st.mode == NAV_MODE_HELIX) {
                        float el_s = static_cast<float>(t_now - s_st.t0_ms) / 1000.0f;
                        engage_offb_locked(p, t_now);
                        float frac = clampf(el_s / s_st.dur_s, 0.0f, 1.0f);
                        float alt_cmd = s_st.alt1 + (s_st.alt2 - s_st.alt1) * frac;
                        float omega = (static_cast<float>(s_st.n_turns) * kTwoPi) / s_st.dur_s;
                        // Closed-loop JPL Helix coverage: continue smooth rotation past dur_s (bounded +11s)
                        // ONLY if any of the 18 angular sectors still lacks a verified stereo pair!
                        float yaw_cmd = wrap_pi(s_st.y0 + omega * el_s);
                        (void)px4_sp_ned(s_st.hx, s_st.hy, p.home_z - alt_cmd, yaw_cmd);
                        s_st.dist_xy = 0.0f;
                        s_st.dist_z = fabsf(s_st.alt2 - alt);
                        if (el_s >= s_st.dur_s + 0.4f) {
                            uint32_t m1 = 0, m2 = 0;
                            int nb = 18;
                            float miss_deg = -1.0f;
                            int cov = sentai_geom_hx_cov(&m1, &m2, &nb, &miss_deg);
                            if (cov >= nb || el_s >= s_st.dur_s + 11.0f) {
                                (void)px4_mode_loiter();
                                s_st.state = NAV_STATE_DONE;
                                s_st.mode = NAV_MODE_IDLE;
                                char ev[50];
                                if (cov >= nb) {
                                    snprintf(ev, sizeof(ev), "#0 EVT cov hx=%d/%d m=%05lx",
                                             cov, nb, static_cast<unsigned long>(m2));
                                } else {
                                    snprintf(ev, sizeof(ev), "#0 EVT cov hx=%d/%d m=%05lx ms=%d",
                                             cov, nb, static_cast<unsigned long>(m2), static_cast<int>(miss_deg));
                                }
                                sentai_link_say_async(ev, 6, 2);
                            }
                        }
                    } else if (s_st.mode == NAV_MODE_FOLLOW) {
                        step_fwd_guard_locked(p, t_now, dt_s,
                                              s_st.wps[0][0], s_st.wps[0][1], s_st.wps[0][2],
                                              s_st.spd0, 1.0f);
                    }
                }
            }
            xSemaphoreGive(s_nav_mutex);
        }

        // Exact 20 Hz (50 ms) deterministic control loop
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    printf("[nav] NavTask stopped\r\n");
    s_task_active = false;
    if (s_nav_exit_sem) xSemaphoreGive(s_nav_exit_sem);
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" {

int sentai_nav_start(void) {
    ensure_primitives();
    if (s_running && s_task_active) return 0;
    if (s_task_active && s_nav_exit_sem) {
        if (xSemaphoreTake(s_nav_exit_sem, pdMS_TO_TICKS(300)) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    if (s_task_active) return -2;
    while (xSemaphoreTake(s_nav_exit_sem, 0) == pdTRUE) {}
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -3;
    s_st = NavState{};
    xSemaphoreGive(s_nav_mutex);
    s_running = true;
    s_nav_task = xTaskCreateStatic(
        nav_task_fn, "nav", kNavStackWords, nullptr,
        tskIDLE_PRIORITY + 3, s_nav_stack, &s_nav_tcb);
    if (!s_nav_task) {
        s_running = false;
        return -1;
    }
    return 0;
}

int sentai_nav_stop(void) {
    if (!s_running && !s_task_active) return 0;
    ensure_primitives();
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_st.mode = NAV_MODE_IDLE;
        s_st.state = NAV_STATE_IDLE;
        xSemaphoreGive(s_nav_mutex);
    }
    s_running = false;
    if (s_nav_exit_sem && s_task_active) {
        if (xSemaphoreTake(s_nav_exit_sem, pdMS_TO_TICKS(500)) != pdTRUE) {
            (void)px4_mode_loiter();
            return -1;  // Task still alive — do not clear s_nav_task or reuse TCB
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (s_task_active) {
        (void)px4_mode_loiter();
        return -1;
    }
    s_nav_task = nullptr;
    (void)px4_mode_loiter();
    return 0;
}

int sentai_nav_running(void) {
    return (s_running && s_task_active) ? 1 : 0;
}

void sentai_nav_config(float spd, float v_dn, float fwd_deg, float rel_deg,
                       float micro_m, float micro_v, int obs_stop, float obs_look_m, float wd_s) {
    ensure_primitives();
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(30)) == pdTRUE) {
        s_cfg.spd = clampf(spd, 0.4f, 6.0f);
        s_cfg.v_dn = clampf(v_dn, 0.3f, 3.0f);
        s_cfg.fwd_deg = clampf(fwd_deg, 10.0f, 90.0f);
        s_cfg.rel_deg = clampf(rel_deg, 5.0f, 60.0f);
        s_cfg.micro_m = clampf(micro_m, 0.0f, 4.0f);
        s_cfg.micro_v = clampf(micro_v, 0.1f, 2.0f);
        s_cfg.obs_stop = obs_stop ? 1 : 0;
        s_cfg.obs_look_m = clampf(obs_look_m, 3.0f, 25.0f);
        s_cfg.wd_s = (wd_s > 0.0f) ? wd_s : 0.0f;
        xSemaphoreGive(s_nav_mutex);
    }
}

int sentai_nav_goto(float tx, float ty, float tz, float spd, int obs_guard, uint32_t timeout_ms) {
    if (!isfinite(tx) || !isfinite(ty) || !isfinite(tz)) return -3;
    if (!sentai_nav_running()) {
        int rc = sentai_nav_start();
        if (rc != 0) return rc;
    }
    uint32_t t_now = now_ms();
    sentai_link_pose_t p;
    if (!sentai_link_get_pose(&p) || !pose_is_valid_fresh(p, t_now)) return -1;
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -2;
    reset_carrot_locked(p, t_now);
    s_st.wps[0][0] = tx; s_st.wps[0][1] = ty; s_st.wps[0][2] = tz;
    s_st.wp_n = 1; s_st.wp_i = 0;
    s_st.spd0 = (isfinite(spd) && spd > 0.1f) ? spd : s_cfg.spd;
    s_st.obs_guard = obs_guard ? 1 : 0;
    s_st.timeout_ms = (timeout_ms > 1000u) ? timeout_ms : 60000u;
    s_st.mode = NAV_MODE_GOTO;
    s_st.state = NAV_STATE_ACTIVE;
    xSemaphoreGive(s_nav_mutex);
    return 0;
}

int sentai_nav_waypoints(const float* xyz_triples, int count, float spd0, float spd_rest,
                         int obs_guard, uint32_t timeout_ms) {
    if (!xyz_triples || count <= 0) return -3;
    int n = (count > kMaxWps) ? kMaxWps : count;
    for (int i = 0; i < n; ++i) {
        if (!isfinite(xyz_triples[3 * i + 0]) ||
            !isfinite(xyz_triples[3 * i + 1]) ||
            !isfinite(xyz_triples[3 * i + 2])) {
            return -3;
        }
    }
    if (!sentai_nav_running()) {
        int rc = sentai_nav_start();
        if (rc != 0) return rc;
    }
    uint32_t t_now = now_ms();
    sentai_link_pose_t p;
    if (!sentai_link_get_pose(&p) || !pose_is_valid_fresh(p, t_now)) return -1;
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -2;
    reset_carrot_locked(p, t_now);
    for (int i = 0; i < n; ++i) {
        s_st.wps[i][0] = xyz_triples[3 * i + 0];
        s_st.wps[i][1] = xyz_triples[3 * i + 1];
        s_st.wps[i][2] = xyz_triples[3 * i + 2];
    }
    s_st.wp_n = n; s_st.wp_i = 0;
    s_st.spd0 = (isfinite(spd0) && spd0 > 0.1f) ? spd0 : s_cfg.spd;
    s_st.spd_rest = (isfinite(spd_rest) && spd_rest > 0.1f) ? spd_rest : s_st.spd0;
    s_st.obs_guard = obs_guard ? 1 : 0;
    s_st.timeout_ms = (timeout_ms > 1000u) ? timeout_ms : 90000u;
    s_st.mode = NAV_MODE_WAYPOINTS;
    s_st.state = NAV_STATE_ACTIVE;
    xSemaphoreGive(s_nav_mutex);
    return 0;
}

int sentai_nav_yaw(float x, float y, float z, float target_yaw, uint32_t timeout_ms) {
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || !isfinite(target_yaw)) return -3;
    if (!sentai_nav_running()) {
        int rc = sentai_nav_start();
        if (rc != 0) return rc;
    }
    uint32_t t_now = now_ms();
    sentai_link_pose_t p;
    if (!sentai_link_get_pose(&p) || !pose_is_valid_fresh(p, t_now)) return -1;
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -2;
    reset_carrot_locked(p, t_now);
    s_st.wps[0][0] = x; s_st.wps[0][1] = y; s_st.wps[0][2] = z;
    s_st.tyaw = wrap_pi(target_yaw);
    s_st.obs_guard = 0;
    s_st.timeout_ms = (timeout_ms > 1000u) ? timeout_ms : 20000u;
    s_st.mode = NAV_MODE_YAW;
    s_st.state = NAV_STATE_ACTIVE;
    xSemaphoreGive(s_nav_mutex);
    return 0;
}

int sentai_nav_helix(float hx, float hy, float alt1, float alt2, float dur_s,
                     int n_turns, float y0, uint32_t timeout_ms) {
    if (!isfinite(hx) || !isfinite(hy) || !isfinite(alt1) || !isfinite(alt2) || !isfinite(y0)) return -3;
    if (!sentai_nav_running()) {
        int rc = sentai_nav_start();
        if (rc != 0) return rc;
    }
    uint32_t t_now = now_ms();
    sentai_link_pose_t p;
    if (!sentai_link_get_pose(&p) || !pose_is_valid_fresh(p, t_now)) return -1;
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -2;
    reset_carrot_locked(p, t_now);
    s_st.hx = hx; s_st.hy = hy;
    s_st.alt1 = alt1; s_st.alt2 = alt2;
    s_st.dur_s = clampf(dur_s, 8.0f, 60.0f);
    s_st.n_turns = (n_turns >= 2 && n_turns <= 4) ? n_turns : 3;
    s_st.y0 = y0;
    s_st.obs_guard = 0;
    s_st.timeout_ms = (timeout_ms > 1000u) ? timeout_ms : 90000u;
    s_st.mode = NAV_MODE_HELIX;
    s_st.state = NAV_STATE_ACTIVE;
    xSemaphoreGive(s_nav_mutex);
    return 0;
}

int sentai_nav_follow_target(float tx, float ty, float tz, float spd, uint32_t timeout_ms) {
    if (!isfinite(tx) || !isfinite(ty) || !isfinite(tz)) return -3;
    if (!sentai_nav_running()) {
        int rc = sentai_nav_start();
        if (rc != 0) return rc;
    }
    uint32_t t_now = now_ms();
    sentai_link_pose_t p;
    if (!sentai_link_get_pose(&p) || !pose_is_valid_fresh(p, t_now)) return -1;
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return -2;
    if (s_st.state != NAV_STATE_ACTIVE || s_st.mode != NAV_MODE_FOLLOW) {
        reset_carrot_locked(p, t_now);
        s_st.timeout_ms = (timeout_ms > 1000u) ? timeout_ms : 60000u;
    }
    s_st.wps[0][0] = tx; s_st.wps[0][1] = ty; s_st.wps[0][2] = tz;
    s_st.spd0 = (isfinite(spd) && spd > 0.1f) ? spd : 1.8f;
    s_st.obs_guard = 0;
    s_st.mode = NAV_MODE_FOLLOW;
    s_st.state = NAV_STATE_ACTIVE;
    xSemaphoreGive(s_nav_mutex);
    return 0;
}

int sentai_nav_hold(void) {
    ensure_primitives();
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(40)) == pdTRUE) {
        s_st.mode = NAV_MODE_IDLE;
        s_st.state = NAV_STATE_IDLE;
        xSemaphoreGive(s_nav_mutex);
    }
    return px4_mode_loiter() ? 0 : -1;
}

void sentai_nav_status(sentai_nav_status_t* out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->running = sentai_nav_running();
    ensure_primitives();
    if (xSemaphoreTake(s_nav_mutex, pdMS_TO_TICKS(25)) == pdTRUE) {
        out->state = s_st.state;
        out->mode = s_st.mode;
        out->leg_idx = s_st.wp_i;
        out->leg_tot = s_st.wp_n;
        out->dist_xy = s_st.dist_xy;
        out->dist_z = s_st.dist_z;
        out->fwd_pct = (s_st.fwd_tot <= 0) ? 100 : static_cast<int32_t>((100.0f * s_st.fwd_ok) / s_st.fwd_tot);
        out->max_bk = s_st.max_bk;
        out->haz_hit = s_st.haz_hit;
        out->haz_d = s_st.haz_d;
        out->haz_z0 = s_st.haz_z0;
        out->haz_z1 = s_st.haz_z1;
        out->yaw_aligning = s_st.aligning ? 1 : 0;
        out->offb_active = (s_st.state == NAV_STATE_ACTIVE && s_st.offb_engage_cnt > 0) ? 1 : 0;
        xSemaphoreGive(s_nav_mutex);
    }
}

}  // extern "C"
