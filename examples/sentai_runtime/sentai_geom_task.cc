// sentai_geom_task.cc -- Dedicated FreeRTOS C++ Background Worker (GeomTask)
// Mirrors CameraTask / PrepTask / InferTask / SlamTask / SafetyTask:
//   - Static TCB, static stack in .sdram_bss, static mutex (NASA/JPL §1.4: zero heap)
//   - Reads live PX4 pose directly from sentai_link_get_pose() (zero Python loop)
//   - Runs continuous dual-cam (cam0 + cam1) 3D voxel updates @ 20 Hz (~2-5 ms compute)
//   - Runs autonomous C++ yaw-matched Helix capture & background Helix 3D voxel solve
//   - MicroPython acts strictly as a high-level Mission State Machine (start/stop/status).

#include "sentai_geom.h"
#include "sentai_link.h"
#include "sentai_prep.h"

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

inline float wrap_pi(float a) {
    if (!isfinite(a)) return 0.0f;
    return remainderf(a, kTwoPi);
}

inline uint32_t now_ms(void) {
    return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

// Static RTOS storage (routed to .sdram_bss via linker script)
constexpr unsigned kGeomStackWords = configMINIMAL_STACK_SIZE * 32;
static StaticTask_t      s_geom_tcb;
static StackType_t       s_geom_stack[kGeomStackWords];
static TaskHandle_t      s_geom_task = nullptr;
static StaticSemaphore_t s_geom_mutex_buf;
static SemaphoreHandle_t s_geom_mutex = nullptr;
static StaticSemaphore_t s_geom_exit_buf;
static SemaphoreHandle_t s_geom_exit_sem = nullptr;

static volatile bool     s_running = false;
static volatile bool     s_task_active = false;
static volatile int      s_mode = GEOM_MODE_IDLE;
static volatile int      s_cam_mask = 3;
static volatile int32_t  s_last_ms = 0;

// Autonomous C++ JPL Closed-Loop 18-Sector (20 deg) Helix Coverage State (ZERO open-loop time assumptions!)
constexpr int kMaxRefYaws = 18;
static int      s_hx_n_turns = 3;
static int      s_hx_dur_ms = 30000;
static int      s_hx_max_t1 = 18;
static uint32_t s_hx_t0_ms = 0;
static uint32_t s_hx_last_seq = 0xFFFFFFFFu;
static uint32_t s_hx_mask_t1 = 0;   // bits 0..nbins-1: Turn-1 reference captured
static uint32_t s_hx_mask_t2 = 0;   // bits 0..nbins-1: Verified stereo pair (t1, t2) captured!
static uint32_t s_hx_mask_t3 = 0;   // bits 0..nbins-1: Optional 2nd stereo pair on 3-turn helix
static float    s_hx_bin_alt1[kMaxRefYaws];
static float    s_hx_bin_yaw1[kMaxRefYaws];
static float    s_hx_bin_alt2[kMaxRefYaws];
static float    s_hx_bin_yaw2[kMaxRefYaws];

static volatile int32_t  s_hx_done = 0;
static volatile int32_t  s_hx_solved_live = 0;
static volatile int32_t  s_hx_new_vox = 0;
static volatile int32_t  s_hx_solve_ms = 0;
static volatile float    s_vis_agl = -1.0f;
static volatile float    s_z_surf = 0.0f;

void ensure_primitives(void) {
    taskENTER_CRITICAL();
    if (!s_geom_mutex) {
        s_geom_mutex = xSemaphoreCreateMutexStatic(&s_geom_mutex_buf);
    }
    if (!s_geom_exit_sem) {
        s_geom_exit_sem = xSemaphoreCreateBinaryStatic(&s_geom_exit_buf);
    }
    taskEXIT_CRITICAL();
}

void step_helix_cap(const sentai_link_pose_t& pose, float alt, uint32_t t_now) {
    uint32_t el_ms = t_now - s_hx_t0_ms;
    if (el_ms < 500u) return;

    if (!isfinite(pose.yaw)) return;
    int n_bins = (s_hx_max_t1 >= 6 && s_hx_max_t1 <= kMaxRefYaws) ? s_hx_max_t1 : 18;
    float yaw_pos = wrap_pi(pose.yaw);
    if (yaw_pos < 0.0f) yaw_pos += kTwoPi;
    float bin_w = kTwoPi / static_cast<float>(n_bins);
    int bin = static_cast<int>(yaw_pos / bin_w);
    if (bin < 0) bin = 0;
    if (bin >= n_bins) bin = n_bins - 1;
    uint32_t bit = 1u << bin;

    // Decide strictly from REAL per-sector coverage bitmasks (ZERO time-based blind sectors!)
    int action = 0;  // 1 = capture Turn-1 ref, 2 = capture Turn-2 verified pair, 3 = capture Turn-3 bonus pair
    if (!(s_hx_mask_t1 & bit)) {
        // Capture clean Turn-1 reference when inside central 70% of bin
        float b_ctr = (bin + 0.5f) * bin_w;
        if (fabsf(wrap_pi(pose.yaw - b_ctr)) <= 0.42f * bin_w) {
            action = 1;
        }
    } else if (!(s_hx_mask_t2 & bit)) {
        // Require genuine vertical stereo baseline >= 4.2m & <= 11.8m AND matched yaw <= 8 deg!
        float dz = alt - s_hx_bin_alt1[bin];
        if (dz >= 4.2f && dz <= 11.8f && fabsf(wrap_pi(pose.yaw - s_hx_bin_yaw1[bin])) <= 0.14f) {
            action = 2;
        }
    } else if (s_hx_n_turns >= 3 && !(s_hx_mask_t3 & bit)) {
        float dz2 = alt - s_hx_bin_alt2[bin];
        if (dz2 >= 4.2f && dz2 <= 11.8f && fabsf(wrap_pi(pose.yaw - s_hx_bin_yaw2[bin])) <= 0.14f) {
            action = 3;
        }
    }
    if (action == 0) return;

    if (sentai_geom_lock(50)) {
        uint32_t seq = 0;
        int is_t2 = (action == 1) ? 0 : 1;
        int rc = sentai_geom_hx_push(is_t2, alt, pose.yaw, pose.x, pose.y, pose.pitch, pose.roll, &seq);
        if (rc >= 0 && seq != s_hx_last_seq) {
            s_hx_last_seq = seq;
            if (action == 1) {
                s_hx_mask_t1 |= bit;
                s_hx_bin_alt1[bin] = alt;
                s_hx_bin_yaw1[bin] = pose.yaw;
            } else if (action == 2) {
                s_hx_mask_t2 |= bit;
                s_hx_bin_alt2[bin] = alt;
                s_hx_bin_yaw2[bin] = pose.yaw;
                // On 3-turn helix, also push into t1 so Turn 3 forms a 2nd independent stereo pair!
                if (s_hx_n_turns >= 3) {
                    sentai_geom_hx_push(0, alt, pose.yaw, pose.x, pose.y, pose.pitch, pose.roll, nullptr);
                }
                // Live incremental solve (~10 ms): stream building/tree cubes LIVE during Helix climb!
                int f2_idx = rc - 1;
                if (f2_idx >= 0) {
                    int nv = 0; float dy = 0.0f;
                    uint32_t tp0 = now_ms();
                    sentai_geom_hx_solve_step(f2_idx, &nv, &dy);
                    s_last_ms = static_cast<int32_t>(now_ms() - tp0);
                    s_hx_new_vox += nv;
                    s_hx_solved_live = f2_idx + 1;
                    s_hx_done = s_hx_solved_live;
                }
            } else if (action == 3) {
                s_hx_mask_t3 |= bit;
                int f2_idx = rc - 1;
                if (f2_idx >= 0) {
                    int nv = 0; float dy = 0.0f;
                    uint32_t tp0 = now_ms();
                    sentai_geom_hx_solve_step(f2_idx, &nv, &dy);
                    s_last_ms = static_cast<int32_t>(now_ms() - tp0);
                    s_hx_new_vox += nv;
                    s_hx_solved_live = f2_idx + 1;
                    s_hx_done = s_hx_solved_live;
                }
            }
        }
        sentai_geom_unlock();
    }
}

void run_helix_solve_bg(void) {
    uint32_t t0 = now_ms();
    int n1 = 0, n2 = 0;
    if (sentai_geom_lock(100)) {
        sentai_geom_hx_counts(&n1, &n2);
        sentai_geom_unlock();
    }
    int start_i = s_hx_solved_live;
    if (start_i < 0) start_i = 0;
    s_hx_done = start_i;
    for (int i = start_i; i < n2 && s_running && s_mode == GEOM_MODE_HELIX_SOLVE; ++i) {
        int nv = 0;
        float dy = 0.0f;
        uint32_t tp0 = now_ms();
        if (sentai_geom_lock(100)) {
            sentai_geom_hx_solve_step(i, &nv, &dy);
            sentai_geom_unlock();
        }
        s_last_ms = static_cast<int32_t>(now_ms() - tp0);
        s_hx_new_vox += nv;
        s_hx_done = i + 1;
        // Brief yield so CameraTask / LinkRxTask / MicroPython never experience latency
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    s_hx_solve_ms = static_cast<int32_t>(now_ms() - t0);
    if (sentai_geom_lock(100)) {
        sentai_geom_hx_clear();
        sentai_geom_reset_kf();
        sentai_geom_unlock();
    }
    if (s_mode == GEOM_MODE_HELIX_SOLVE) {
        s_mode = GEOM_MODE_LIVE;
    }
}

void geom_task_fn(void* /*param*/) {
    s_task_active = true;
    printf("[geom] GeomTask started\r\n");
    // EXP-s284: the mapper reads the per-camera 80x60 grey images that
    // PrepTask produces for the FLOW_GRAY slot.  That slot was enabled only
    // by flow.start(), so mapping silently depended on the flow task (35 %
    // CPU) although it uses none of its results.  The task now holds its own
    // reference for as long as it runs.
    const int slot_ref = sentai_prep_slot_enable(SENTAI_PREP_SLOT_FLOW_GRAY_80x60);

    while (s_running) {
        int mode = s_mode;
        if (mode == GEOM_MODE_HELIX_SOLVE) {
            run_helix_solve_bg();
            continue;
        }
        if (mode == GEOM_MODE_IDLE) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        sentai_link_pose_t pose;
        if (sentai_link_get_pose(&pose)) {
            uint32_t t_now = now_ms();
            float alt = pose.home_set ? -(pose.z - pose.home_z) : pose.rel_alt;

            if (mode == GEOM_MODE_HELIX_CAP) {
                step_helix_cap(pose, alt, t_now);
            } else if (mode == GEOM_MODE_LIVE) {
                if (alt >= 2.6f) {
                    uint32_t ts0 = now_ms();
                    int hc0 = 0, hc1 = 0;
                    float vagl = alt, zsurf = s_z_surf;
                    int ran = 0;
                    if (sentai_geom_lock(40)) {
                        ran = sentai_geom_step(alt, pose.x, pose.y, pose.yaw, pose.pitch, pose.roll,
                                               t_now, s_cam_mask, &hc0, &hc1, &vagl, &zsurf);
                        sentai_geom_unlock();
                    }
                    if (ran != 0) {
                        s_last_ms = static_cast<int32_t>(now_ms() - ts0);
                        s_vis_agl = vagl;
                        s_z_surf = zsurf;
                    }
                } else {
                    if (sentai_geom_lock(20)) {
                        sentai_geom_reset_kf();
                        sentai_geom_unlock();
                    }
                }
            }
        }
        // Deterministic 20 Hz (50 ms) background perception loop
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (slot_ref > 0) (void)sentai_prep_slot_disable(SENTAI_PREP_SLOT_FLOW_GRAY_80x60);
    printf("[geom] GeomTask stopped\r\n");
    s_task_active = false;
    if (s_geom_exit_sem) xSemaphoreGive(s_geom_exit_sem);
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" {

int sentai_geom_lock(uint32_t timeout_ms) {
    ensure_primitives();
    return (xSemaphoreTake(s_geom_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) ? 1 : 0;
}

void sentai_geom_unlock(void) {
    if (s_geom_mutex) xSemaphoreGive(s_geom_mutex);
}

int sentai_geom_task_start(int cam_mask) {
    ensure_primitives();
    s_cam_mask = (cam_mask & 3) ? (cam_mask & 3) : 3;
    s_mode = GEOM_MODE_LIVE;
    if (s_running && s_task_active) return 0;  // idempotent

    // Wait briefly if a previous task instance is finishing exit
    if (s_task_active && s_geom_exit_sem) {
        if (xSemaphoreTake(s_geom_exit_sem, pdMS_TO_TICKS(300)) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    if (s_task_active) return -2;

    while (xSemaphoreTake(s_geom_exit_sem, 0) == pdTRUE) {}
    s_running = true;
    s_geom_task = xTaskCreateStatic(
        geom_task_fn, "geom", kGeomStackWords, nullptr,
        tskIDLE_PRIORITY + 2, s_geom_stack, &s_geom_tcb);
    if (!s_geom_task) {
        s_running = false;
        return -1;
    }
    return 0;
}

int sentai_geom_task_stop(void) {
    if (!s_running && !s_task_active) return 0;
    s_mode = GEOM_MODE_IDLE;
    s_running = false;
    if (s_geom_exit_sem && s_task_active) {
        if (xSemaphoreTake(s_geom_exit_sem, pdMS_TO_TICKS(600)) != pdTRUE) {
            return -1;  // Task still alive — do not clear s_geom_task or reuse TCB
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (s_task_active) return -1;
    s_geom_task = nullptr;
    return 0;
}

int sentai_geom_task_running(void) {
    return (s_running && s_task_active) ? 1 : 0;
}

int sentai_geom_task_set_mode(int mode, int cam_mask) {
    if (cam_mask >= 0 && (cam_mask & 3)) s_cam_mask = (cam_mask & 3);
    if (mode >= GEOM_MODE_IDLE && mode <= GEOM_MODE_HELIX_SOLVE) {
        s_mode = mode;
    }
    return s_mode;
}

int sentai_geom_task_hx_start(int n_turns, int dur_ms, int max_t1) {
    ensure_primitives();
    if (!s_running || !s_task_active) {
        int rc = sentai_geom_task_start(3);
        if (rc != 0) return rc;
    }
    if (sentai_geom_lock(100)) {
        sentai_geom_hx_clear();
        sentai_geom_reset_kf();
        s_hx_n_turns = (n_turns >= 2 && n_turns <= 3) ? n_turns : 3;
        s_hx_dur_ms = (dur_ms >= 8000 && dur_ms <= 60000) ? dur_ms : 30000;
        s_hx_max_t1 = (max_t1 >= 6 && max_t1 <= kMaxRefYaws) ? max_t1 : 18;
        s_hx_t0_ms = now_ms();
        s_hx_last_seq = 0xFFFFFFFFu;
        s_hx_mask_t1 = 0;
        s_hx_mask_t2 = 0;
        s_hx_mask_t3 = 0;
        memset(s_hx_bin_alt1, 0, sizeof(s_hx_bin_alt1));
        memset(s_hx_bin_yaw1, 0, sizeof(s_hx_bin_yaw1));
        memset(s_hx_bin_alt2, 0, sizeof(s_hx_bin_alt2));
        memset(s_hx_bin_yaw2, 0, sizeof(s_hx_bin_yaw2));
        s_hx_done = 0;
        s_hx_solved_live = 0;
        s_hx_new_vox = 0;
        s_hx_solve_ms = 0;
        s_mode = GEOM_MODE_HELIX_CAP;
        sentai_geom_unlock();
        return 0;
    }
    return -3;
}

int sentai_geom_task_hx_solve_bg(void) {
    if (!s_running || !s_task_active) return -1;
    s_hx_solve_ms = 0;
    s_mode = GEOM_MODE_HELIX_SOLVE;
    return 0;
}

void sentai_geom_task_status(sentai_geom_status_t* out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->running = (s_running && s_task_active) ? 1 : 0;
    out->mode = s_mode;
    out->last_ms = s_last_ms;
    out->hx_done = s_hx_done;
    out->hx_new_vox = s_hx_new_vox;
    out->hx_solve_ms = s_hx_solve_ms;
    if (sentai_geom_lock(30)) {
        sentai_geom_stats_t st;
        sentai_geom_stats(&st);
        out->nav_vox = st.nav_vox;
        out->nav_cols = st.nav_cols;
        out->land_haz = st.land_haz;
        out->land_flat = st.land_flat;
        out->pairs_c0 = st.pairs_c0;
        out->pairs_c1 = st.pairs_c1;
        out->vis_agl = st.vis_agl;
        out->z_surf = st.z_surf;
        int n1 = 0, n2 = 0;
        sentai_geom_hx_counts(&n1, &n2);
        out->hx_n1 = n1;
        out->hx_n2 = n2;
        sentai_geom_unlock();
    } else {
        out->vis_agl = s_vis_agl;
        out->z_surf = s_z_surf;
    }
}

int sentai_geom_hx_cov(uint32_t* mask_t1_out, uint32_t* mask_t2_out,
                       int* n_bins_out, float* miss_deg_out) {
    int n_bins = (s_hx_max_t1 >= 6 && s_hx_max_t1 <= kMaxRefYaws) ? s_hx_max_t1 : 18;
    uint32_t m1 = s_hx_mask_t1;
    uint32_t m2 = s_hx_mask_t2;
    int cov = 0;
    int first_miss = -1;
    for (int b = 0; b < n_bins; ++b) {
        if (m2 & (1u << b)) cov++;
        else if (first_miss < 0) first_miss = b;
    }
    if (mask_t1_out) *mask_t1_out = m1;
    if (mask_t2_out) *mask_t2_out = m2;
    if (n_bins_out) *n_bins_out = n_bins;
    if (miss_deg_out) *miss_deg_out = (first_miss >= 0) ? ((first_miss + 0.5f) * (360.0f / n_bins)) : -1.0f;
    return cov;
}

}  // extern "C"
