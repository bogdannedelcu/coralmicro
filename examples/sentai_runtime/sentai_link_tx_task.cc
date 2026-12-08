// sentai_link_tx_task.cc -- Dedicated FreeRTOS C++ LinkTxTask (P0)
// Eliminates ALL synchronous sleep_ms() stalls from MicroPython:
//   - Non-blocking sentai_link_say_async(msg, sev, rep) with 48-slot ring buffer
//   - Automatic 1 Hz MAVLink HEARTBEAT TX
//   - Direct C++ draining & paced streaming of Sparse Chunk 3D Greedy Merged AABBs
//     (#0 EVT chk <cid> <n> + #0 EVT vox <cid>,x0,y0,z0,dx,dy,dz,c;...)
//   - Optional 10 Hz OBSTACLE_DISTANCE (msgid 330) feeder

#include "sentai_link.h"
#include "sentai_geom.h"
#include "sentai_relief.h"

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace {

inline uint32_t now_ms(void) {
    return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

constexpr unsigned kTxStackWords = configMINIMAL_STACK_SIZE * 32;
static StaticTask_t      s_tx_tcb;
static StackType_t       s_tx_stack[kTxStackWords];
static TaskHandle_t      s_tx_task = nullptr;
static StaticSemaphore_t s_tx_mutex_buf;
static SemaphoreHandle_t s_tx_mutex = nullptr;
static StaticSemaphore_t s_tx_exit_buf;
static SemaphoreHandle_t s_tx_exit_sem = nullptr;

static volatile bool     s_running = false;
static volatile bool     s_task_active = false;
static volatile int      s_hb_type = 18;
static volatile int      s_map_stream_en = 1;

// Non-blocking say() ring buffer (48 slots, supports rep=2 with +65ms async repeat!)
constexpr int kSayCap = 48;
struct SayItem {
    uint8_t used;
    uint8_t sev;
    uint8_t rem_reps;
    uint32_t due_ms;
    char text[50];
};
static SayItem s_say_q[kSayCap];
static int s_say_head = 0;

// Active chunk streaming staging buffer (one chunk at a time -> atomic replace on Web Console!)
constexpr int kMaxChunkBoxes = 64;
static uint16_t s_cur_cid = 0;
static int16_t  s_cur_bx = 0, s_cur_by = 0, s_cur_bz = 0, s_cur_step = 5;
static sentai_geom_aabb_t s_cur_boxes[kMaxChunkBoxes];
static int s_cur_n = 0;
static int s_cur_idx = 0;
static int s_dump_cursor = -1;  // >= 0 during explicit MAP dump

// Optional 10 Hz OBSTACLE_DISTANCE feeder
static volatile int      s_obs_mode = 0;
static volatile uint16_t s_obs_cm = 120;
static volatile uint32_t s_obs_until_ms = 0;
static volatile uint32_t s_obs_sent = 0;

void ensure_primitives(void) {
    taskENTER_CRITICAL();
    if (!s_tx_mutex) s_tx_mutex = xSemaphoreCreateMutexStatic(&s_tx_mutex_buf);
    if (!s_tx_exit_sem) s_tx_exit_sem = xSemaphoreCreateBinaryStatic(&s_tx_exit_buf);
    taskEXIT_CRITICAL();
}

void push_say_locked(const char* text, uint8_t sev, int rep) {
    if (!text || !text[0]) return;
    // Find free slot starting from head
    int slot = -1;
    for (int i = 0; i < kSayCap; ++i) {
        int idx = (s_say_head + i) % kSayCap;
        if (!s_say_q[idx].used) { slot = idx; break; }
    }
    if (slot < 0) {
        // Ring full: overwrite oldest slot
        slot = s_say_head;
        s_say_head = (s_say_head + 1) % kSayCap;
    }
    SayItem& it = s_say_q[slot];
    it.used = 1;
    it.sev = sev;
    it.rem_reps = static_cast<uint8_t>((rep > 1) ? 2 : 1);
    it.due_ms = 0;  // send ASAP
    strncpy(it.text, text, 49);
    it.text[49] = '\0';
}

bool pop_due_say(uint32_t t_now, char out[50], uint8_t* sev_out) {
    if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(20)) != pdTRUE) return false;
    bool found = false;
    for (int i = 0; i < kSayCap; ++i) {
        int idx = (s_say_head + i) % kSayCap;
        SayItem& it = s_say_q[idx];
        if (!it.used) continue;
        if (it.due_ms != 0 && static_cast<int32_t>(t_now - it.due_ms) < 0) continue;
        memcpy(out, it.text, 50);
        *sev_out = it.sev;
        if (it.rem_reps > 1) {
            it.rem_reps--;
            it.due_ms = t_now + 65u;
        } else {
            it.used = 0;
            if (idx == s_say_head) s_say_head = (s_say_head + 1) % kSayCap;
        }
        found = true;
        break;
    }
    xSemaphoreGive(s_tx_mutex);
    return found;
}

// EXP-s289: chunk ids of the plane + parallax height map (sentai_relief) on the console.  The old voxel
// engine uses 100.. (macro) and 200.. (micro).
constexpr uint16_t kReliefCidBase = 1000;
constexpr uint32_t kReliefMinGapMs = 2500;         // one chunk is re-sent at most this often

// sentai_relief_box_t and sentai_geom_aabb_t share identical wire layout; verify at compile time
// so we can pop directly into s_cur_boxes[] without a duplicate static staging buffer or copy loop.
static_assert(sizeof(sentai_relief_box_t) == sizeof(sentai_geom_aabb_t), "box struct size mismatch");
static_assert(offsetof(sentai_relief_box_t, x0_dm) == offsetof(sentai_geom_aabb_t, x0_dm), "x0_dm offset");
static_assert(offsetof(sentai_relief_box_t, y0_dm) == offsetof(sentai_geom_aabb_t, y0_dm), "y0_dm offset");
static_assert(offsetof(sentai_relief_box_t, z0_dm) == offsetof(sentai_geom_aabb_t, z0_dm), "z0_dm offset");
static_assert(offsetof(sentai_relief_box_t, dx_dm) == offsetof(sentai_geom_aabb_t, dx_dm), "dx_dm offset");
static_assert(offsetof(sentai_relief_box_t, dy_dm) == offsetof(sentai_geom_aabb_t, dy_dm), "dy_dm offset");
static_assert(offsetof(sentai_relief_box_t, dz_dm) == offsetof(sentai_geom_aabb_t, dz_dm), "dz_dm offset");
static_assert(offsetof(sentai_relief_box_t, cls)   == offsetof(sentai_geom_aabb_t, cls),   "cls offset");

// Next dirty chunk of the height map directly into s_cur_boxes[].  Returns the number of boxes (0 = none).
int pop_relief_chunk(uint32_t t_now, uint16_t* cid, int16_t* bx, int16_t* by) {
    int chunk = 0;
    const int n = sentai_relief_pop_dirty_chunk(
        t_now, kReliefMinGapMs, &chunk, bx, by,
        reinterpret_cast<sentai_relief_box_t*>(s_cur_boxes), kMaxChunkBoxes);
    if (n <= 0) return 0;                            // not running / nothing new
    *cid = static_cast<uint16_t>(kReliefCidBase + chunk);
    return n;
}

void tick_map_chunk_stream(uint32_t t_now, uint32_t* last_map_tx_ms, uint32_t* last_stat_tx_ms, uint32_t* last_tot_p) {
    int dump_cursor, cur_idx, cur_n;
    taskENTER_CRITICAL();
    dump_cursor = s_dump_cursor;
    cur_idx = s_cur_idx;
    cur_n = s_cur_n;
    taskEXIT_CRITICAL();

    if (!s_map_stream_en && dump_cursor < 0) return;
    // 5x Turbo Chunk Streaming: 85ms pacing x 5 boxes/pkt = up to 58 boxes/sec over 57.6k radio!
    if ((t_now - *last_map_tx_ms) < 85u) return;

    // If no active chunk in flight, pop next dirty chunk (or next MAP dump chunk)
    if (cur_idx >= cur_n) {
        int n = 0;
        uint16_t cid = 0;
        int16_t bx = 0, by = 0, bz = 0, step = 5;
        if (dump_cursor >= 0) {
            int next_cursor = dump_cursor;
            if (sentai_geom_lock(30)) {
                n = sentai_geom_all_chunks_next(&next_cursor, &cid, s_cur_boxes, kMaxChunkBoxes);
                if (n > 0) sentai_geom_chunk_meta(cid, &bx, &by, &bz, &step);
                sentai_geom_unlock();
            }
            if (n < 0) {
                taskENTER_CRITICAL();
                if (s_dump_cursor == dump_cursor) s_dump_cursor = -1;
                taskEXIT_CRITICAL();
                sentai_link_say_async("#0 EVT map_done", 6, 2);
                *last_map_tx_ms = t_now;
                return;
            }
            taskENTER_CRITICAL();
            if (s_dump_cursor == dump_cursor) s_dump_cursor = next_cursor;
            taskEXIT_CRITICAL();
        } else if (s_map_stream_en) {
            if (sentai_geom_lock(30)) {
                n = sentai_geom_pop_dirty_chunk(&cid, s_cur_boxes, kMaxChunkBoxes);
                if (n > 0) sentai_geom_chunk_meta(cid, &bx, &by, &bz, &step);
                sentai_geom_unlock();
            }
            if (n == 0 && cid == 0) {                // nothing from the voxel engine: the height map (EXP-s289)
                n = pop_relief_chunk(t_now, &cid, &bx, &by);
                if (n > 0) { bz = 0; step = 5; } else { cid = 0; }
            }
        }
        if (n > 0) {
            int16_t step_use = (step > 0) ? step : 5;
            taskENTER_CRITICAL();
            s_cur_cid = cid;
            s_cur_bx = bx; s_cur_by = by; s_cur_bz = bz; s_cur_step = step_use;
            s_cur_n = (n > kMaxChunkBoxes) ? kMaxChunkBoxes : n;
            s_cur_idx = 0;
            taskEXIT_CRITICAL();
            char hdr[50];
            snprintf(hdr, sizeof(hdr), "#0 EVT C %u %d %d %d %d %d",
                     static_cast<unsigned>(cid), n, bx, by, bz, step_use);
            sentai_link_say_async(hdr, 6, 2);
            *last_map_tx_ms = t_now;
            return;
        } else if (cid != 0 && n == 0 && dump_cursor < 0) {
            // Chunk became empty (e.g. phantom carved away by free-space carving) -> notify GCS!
            char hdr[50];
            snprintf(hdr, sizeof(hdr), "#0 EVT C %u 0 0 0 0 5", static_cast<unsigned>(cid));
            sentai_link_say_async(hdr, 6, 2);
            *last_map_tx_ms = t_now;
            return;
        }
        // Periodic compact m3d status heartbeat (includes total active onboard chunk count c=mc+uc for delivery audit!)
        // EXP-s283: the full status (three table scans under the geom lock) is
        // built only when the pair counter moved; with the mapper idle this
        // branch used to run it on every pass of the task loop.
        if ((t_now - *last_stat_tx_ms) >= 1800u &&
            sentai_geom_pairs_total() != *last_tot_p) {
            sentai_geom_status_t st;
            sentai_geom_task_status(&st);
            int mc = 0, uc = 0;
            if (sentai_geom_lock(20)) {
                sentai_geom_chunk_counts(&mc, &uc);
                sentai_geom_unlock();
            }
            uint32_t tp = st.pairs_c0 + st.pairs_c1;
            if (tp != *last_tot_p) {
                *last_tot_p = tp;
                *last_stat_tx_ms = t_now;
                char msg[50];
                snprintf(msg, sizeof(msg), "#0 EVT m3d m=%ld p=%lu/%lu c=%d/%d lh=%ld lf=%ld",
                         static_cast<long>(st.mode),
                         static_cast<unsigned long>(st.pairs_c0),
                         static_cast<unsigned long>(st.pairs_c1),
                         mc, uc,
                         static_cast<long>(st.land_haz),
                         static_cast<long>(st.land_flat));
                sentai_link_say_async(msg, 6, 1);
            }
        }
        return;
    }

    // Pack up to 5 chunk-local Octree/Quadtree boxes into ONE <= 49-char STATUSTEXT packet!
    // Format: "#0 EVT V <cid> <r1><r2><r3><r4><r5>" where each record is 7 hex chars: lx,ly,lz,dx,dy,dz,cls
    static const char kHex[17] = "0123456789abcdef";
    uint16_t cur_cid = 0;
    int16_t cur_bx = 0, cur_by = 0, cur_bz = 0, step = 5;
    int batch_n = 0;
    sentai_geom_aabb_t batch[5];
    taskENTER_CRITICAL();
    cur_cid = s_cur_cid;
    cur_bx = s_cur_bx; cur_by = s_cur_by; cur_bz = s_cur_bz;
    step = (s_cur_step > 0) ? s_cur_step : 5;
    cur_n = s_cur_n;
    while (s_cur_idx < s_cur_n && s_cur_idx < kMaxChunkBoxes && batch_n < 5) {
        batch[batch_n++] = s_cur_boxes[s_cur_idx++];
    }
    taskEXIT_CRITICAL();

    char pkt[52];
    int pos = snprintf(pkt, sizeof(pkt), "#0 EVT V %u ", static_cast<unsigned>(cur_cid));
    int packed = 0;
    while (packed < batch_n && pos + 7 <= 49) {
        const sentai_geom_aabb_t& b = batch[packed];
        int lx = (b.x0_dm - cur_bx) / step;
        int ly = (b.y0_dm - cur_by) / step;
        int dx = b.dx_dm / step;
        int dy = b.dy_dm / step;
        int lz = 0, dz = 1;
        if (b.cls >= 1) {
            lz = (b.z0_dm - cur_bz) / step;
            dz = b.dz_dm / step;
        }
        if (lx < 0) lx = 0; else if (lx > 15) lx = 15;
        if (ly < 0) ly = 0; else if (ly > 15) ly = 15;
        if (lz < 0) lz = 0; else if (lz > 15) lz = 15;
        if (dx < 1) dx = 1; else if (dx > 15) dx = 15;
        if (dy < 1) dy = 1; else if (dy > 15) dy = 15;
        if (dz < 1) dz = 1; else if (dz > 15) dz = 15;
        pkt[pos++] = kHex[lx];
        pkt[pos++] = kHex[ly];
        pkt[pos++] = kHex[lz];
        pkt[pos++] = kHex[dx];
        pkt[pos++] = kHex[dy];
        pkt[pos++] = kHex[dz];
        pkt[pos++] = kHex[b.cls & 3];
        packed++;
    }
    pkt[pos] = '\0';
    if (packed > 0) {
        // With 5 boxes/pkt, even a 25-box chunk is only 5 packets -> rep=2 guarantees ~99.9% loss-free delivery!
        int rep = (cur_cid < 200 || cur_n <= 30) ? 2 : 1;
        sentai_link_say_async(pkt, 6, rep);
        *last_map_tx_ms = t_now;
    }
}

void tick_obs_stream(uint32_t t_now, uint32_t* last_obs_ms) {
    int mode = s_obs_mode;
    if (mode == 0 || (t_now - *last_obs_ms) < 100u) return;
    *last_obs_ms = t_now;
    if (mode == 1) {
        if (s_obs_until_ms > 0 && static_cast<int32_t>(t_now - s_obs_until_ms) >= 0) {
            s_obs_mode = 0;
            char msg[50];
            snprintf(msg, sizeof(msg), "#0 EVT obs_done sent=%lu", static_cast<unsigned long>(s_obs_sent));
            sentai_link_say_async(msg, 6, 1);
            return;
        }
        uint16_t bins[72];
        for (int i = 0; i < 72; ++i) bins[i] = 65535u;
        for (int i = 0; i <= 5; ++i) bins[i] = s_obs_cm;
        for (int i = 67; i < 72; ++i) bins[i] = s_obs_cm;
        sentai_link_send_obstacle_distance(bins, 5, 20, 800, 0.0f, 0.0f, 0, 12);
        s_obs_sent++;
    } else if (mode == 2) {
        sentai_link_send_obstacles_from_tracker(800, 20, 70.0f, 5, 0, 0.0f, 0, 12);
        s_obs_sent++;
    } else if (mode == 3) {
        uint16_t bins[72];
        for (int i = 0; i < 72; ++i) bins[i] = 65535u;
        for (int i = 0; i <= 5; ++i) bins[i] = 280;
        for (int i = 67; i < 72; ++i) bins[i] = 280;
        for (int i = 10; i < 16; ++i) bins[i] = 450;
        for (int i = 54; i < 61; ++i) bins[i] = 520;
        sentai_link_send_obstacle_distance(bins, 5, 20, 2000, 0.0f, 0.0f, 0, 12);
        s_obs_sent++;
    }
}

void link_tx_task_fn(void* /*param*/) {
    s_task_active = true;
    uint32_t last_hb = 0;
    uint32_t last_map_tx = 0;
    uint32_t last_stat_tx = 0;
    uint32_t last_obs = 0;
    uint32_t last_tot_p = 0;
    printf("[link_tx] LinkTxTask started\r\n");

    while (s_running) {
        uint32_t t_now = now_ms();

        // 1. Automatic 1 Hz MAVLink HEARTBEAT
        if (s_hb_type > 0 && (t_now - last_hb) >= 1000u) {
            last_hb = t_now;
            sentai_link_send_heartbeat(static_cast<uint8_t>(s_hb_type));
        }

        // 2. Drain dirty merged 3D voxel chunks from GeomTask into non-blocking TX ring
        tick_map_chunk_stream(t_now, &last_map_tx, &last_stat_tx, &last_tot_p);

        // 3. Transmit up to 2 due STATUSTEXT packets per 25ms cycle (smooth UART pacing!)
        for (int k = 0; k < 2; ++k) {
            char msg[50];
            uint8_t sev = 6;
            if (!pop_due_say(t_now, msg, &sev)) break;
            sentai_link_send_statustext(sev, msg);
        }

        // 4. Optional 10 Hz OBSTACLE_DISTANCE
        tick_obs_stream(t_now, &last_obs);

        vTaskDelay(pdMS_TO_TICKS(25));
    }

    printf("[link_tx] LinkTxTask stopped\r\n");
    s_task_active = false;
    if (s_tx_exit_sem) xSemaphoreGive(s_tx_exit_sem);
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" {

int sentai_link_tx_start(int auto_hb_type) {
    ensure_primitives();
    s_hb_type = auto_hb_type;
    if (s_running && s_task_active) return 0;
    if (s_task_active && s_tx_exit_sem) {
        xSemaphoreTake(s_tx_exit_sem, pdMS_TO_TICKS(300));
    }
    if (s_task_active) return -2;
    while (xSemaphoreTake(s_tx_exit_sem, 0) == pdTRUE) {}
    memset(s_say_q, 0, sizeof(s_say_q));
    s_say_head = 0;
    s_cur_n = s_cur_idx = 0;
    s_dump_cursor = -1;
    s_running = true;
    s_tx_task = xTaskCreateStatic(
        link_tx_task_fn, "link_tx", kTxStackWords, nullptr,
        tskIDLE_PRIORITY + 1, s_tx_stack, &s_tx_tcb);
    if (!s_tx_task) {
        s_running = false;
        return -1;
    }
    return 0;
}

int sentai_link_tx_stop(void) {
    if (!s_running && !s_task_active) return 0;
    s_running = false;
    if (s_tx_exit_sem && s_task_active) {
        xSemaphoreTake(s_tx_exit_sem, pdMS_TO_TICKS(500));
    }
    s_tx_task = nullptr;
    return 0;
}

int sentai_link_tx_running(void) {
    return (s_running && s_task_active) ? 1 : 0;
}

int sentai_link_say_async(const char* text, uint8_t severity, int rep) {
    ensure_primitives();
    if (!text || !text[0]) return 0;
    if (!s_running || !s_task_active) {
        // Fallback direct send if LinkTxTask not started yet
        return sentai_link_send_statustext(severity, text);
    }
    if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        push_say_locked(text, severity, rep);
        xSemaphoreGive(s_tx_mutex);
        return 0;
    }
    return -1;
}

void sentai_link_set_map_stream(int enable) {
    s_map_stream_en = enable ? 1 : 0;
}

int sentai_link_trigger_map_dump(void) {
    int mc = 0, uc = 0;
    if (sentai_geom_lock(40)) {
        sentai_geom_chunk_counts(&mc, &uc);
        sentai_geom_unlock();
    }
    taskENTER_CRITICAL();
    s_cur_n = 0;
    s_cur_idx = 0;
    s_dump_cursor = 0;
    taskEXIT_CRITICAL();
    return mc + uc;
}

void sentai_link_set_obs_stream(int mode, uint16_t cm, int dur_s) {
    s_obs_cm = cm;
    s_obs_sent = 0;
    s_obs_until_ms = (mode == 1 && dur_s > 0) ? (now_ms() + static_cast<uint32_t>(dur_s) * 1000u) : 0u;
    s_obs_mode = mode;
}

}  // extern "C"
