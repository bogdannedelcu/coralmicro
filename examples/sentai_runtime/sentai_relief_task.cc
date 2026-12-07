// sentai_relief_task.cc -- EXP-s289: runs sentai_relief (plane + parallax height map, nadir camera) on the
// board, in its own low-priority task.  Bring-up / measurement stage: off by default, started from the
// debug entry sentai.flow.gray_snap(div, 1, 7); it is not part of any flight function yet.
//
// Data flow (event first, no polling):
//   PrepTask (producer)  sentai_relief_offer(): for every 320x240 luma frame of camera 0 the pose is noted
//                        in a short history; every div-th frame is reduced to 160x120 into the hand-over
//                        queue (8 frames) together with the pose held kPoseLagMs before the frame, and the
//                        semaphore is given.  Never blocks; when the queue is full the frame is dropped and
//                        counted.
//   sentai_relief task   blocks on the semaphore, calls sentai_relief_push() (the expensive call, timed with
//                        the microsecond timer) and releases the buffer.  Priority just above idle: the map
//                        is the first work to be shed under load.
//
// Fault model:
//   F1 start while running                 -> 0, nothing changes
//   F2 task / semaphore cannot be created  -> -2, stays off
//   F3 no heap for the arena + queue (1.7 MB) -> -4, stays off
//   F4 module init / camera rejected       -> -5, stays off
//   F5 no valid PX4 pose for a frame       -> frame not used, no_pose++
//   F6 queue full when a frame arrives     -> frame dropped, drops++
//   F7 module returns an error for a frame -> errors++, map unchanged for that frame
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "libs/base/timer.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/semphr.h"
#include "third_party/freertos_kernel/include/task.h"

#include "sentai_link.h"
#include "sentai_relief.h"

extern "C" { extern volatile uint32_t g_cam_isrlog_ts[128], g_cam_isrlog_info[128], g_cam_isrlog_head, g_cam_isrlog_stop_at; }   // interrupt trace, libs/camera/camera_support.c
extern "C" { extern volatile uint32_t g_cam_lbl_same, g_cam_lbl_diff, g_cam_csi_hook_fires, g_camera_sensor_frames; }   // libs/camera/camera_support.c

namespace {

constexpr uint32_t kStackWords = 8192;             // 32 kB: the solver keeps about 16 kB of corner arrays on the stack
constexpr int kPoseHist = 16;                      // poses kept (one per camera-0 frame, about 22 per second)
constexpr uint32_t kPoseLagMs = 250;               // the image is this much older than the pose with the same tick (EXP-s287)
constexpr uint32_t kPoseGapMs = 120;                // history entries further than this from the wanted time are not used
constexpr uint32_t kPoseMaxAgeMs = 300;            // a PX4 pose older than this is not used

struct pose_rec_t {
    uint32_t tick_ms;
    sentai_relief_pose_t p;
};

void* s_arena = nullptr;
float s_n0 = 0.0f, s_e0 = 0.0f;                     // world position of the grid corner of the running map
StackType_t s_stack[kStackWords] __attribute__((section(".sdram_bss")));
StaticTask_t s_tcb;
StaticSemaphore_t s_sem_buf;
SemaphoreHandle_t s_sem = nullptr;
TaskHandle_t s_task = nullptr;

// Hand-over queue, one producer (PrepTask) and one consumer (this task): a solve takes several frame
// periods, the frames that arrive meanwhile wait here instead of being dropped.
constexpr uint32_t kQueue = 8;                     // frames (8 x 19.2 kB)
constexpr size_t kFrame = SENTAI_RELIEF_W * SENTAI_RELIEF_H;
uint8_t* s_in = nullptr;                           // kQueue frames, from the heap with the arena (static SDRAM is full)
sentai_relief_pose_t s_in_pose[kQueue];
volatile uint32_t s_active = 0;
volatile uint32_t s_put = 0, s_get = 0;            // frames written by the producer / taken by the task
volatile uint32_t s_solving = 0;                   // 1 while the task is inside the solver (for stop)

// Forward camera (EXP-s289): raw 320x240 frames wait in their own queue; the task resamples each into the
// nadir view of the ground ahead and pushes it into the second solver context (same map).
constexpr uint32_t kQueue1 = 4;                    // frames (4 x 76.8 kB)
constexpr size_t kFrame1 = 320u * 240u;
constexpr float kFwdNear = 0.36f, kFwdFar = 1.30f; // ground covered by the forward view, in heights ahead
constexpr float kFwdMaxYaw = 0.21f;                // frame pairs that differ more in yaw are not used (rad)
// Forward-camera model: AgentNeon's self-calibration on flight s4 (cam1_fullmodel_s4.json) without the
// radial term: sx, sy, cx, cy, tilt, roll about the axis, mount yaw (rad), attitude gain.
const float kFwdModel[8] = {0.458758f, 0.598717f, 0.111081f, 0.013381f, 0.701651f, 0.050899f, -0.125029f, 1.048496f};
void* s_arena1 = nullptr;
void* s_dense = nullptr;                            // work area of the dense obstacle evidence
bool s_dense_on = true;                            // sentai_relief_task_info(7) / (8): off / on from the next start
uint8_t* s_in1 = nullptr;                          // kQueue1 raw frames, from the heap
uint8_t* s_rect = nullptr;                         // one resampled frame
sentai_relief_pose_t s_in1_pose[kQueue1];
volatile uint32_t s_put1 = 0, s_get1 = 0;
uint32_t s_frame_no1 = 0, s_div1 = 0;              // s_div1 = 0: forward camera off
volatile uint32_t s_pushed1 = 0, s_drops1 = 0, s_no_pose1 = 0, s_solves1 = 0, s_solve_us_sum1 = 0, s_cpu_us_sum1 = 0, s_rect_us_sum = 0;

pose_rec_t s_hist[kPoseHist];
uint32_t s_hist_n = 0;                             // poses written (PrepTask only)
uint32_t s_frame_no = 0, s_div = 3;
constexpr uint32_t kSwapMinTried = 4, kSwapKeys0 = 10, kSwapKeys1 = 3;   // camera label guard (see swap_guard): pairs lost to tracking per keyframe, keyframes in a row
volatile uint32_t s_swap = 0;                      // 1: labels of the two cameras exchanged on the way in
uint32_t s_swaps = 0, s_fail0 = 0, s_fail1 = 0;    // times exchanged; keyframes in a row without a usable pair
// Label change seen in the pictures (label_guard_frame): 20 x 15 samples per frame, the last accepted frame of
// each label, and the frame held back while it looks like the other camera's.
constexpr int kThN = 300;
uint8_t s_th_prev[2][kThN], s_th_cand[2][kThN];
bool s_th_have[2] = {false, false}, s_th_susp[2] = {false, false};
uint32_t s_swaps_seen = 0;                         // exchanges found by the pictures (the rest: by failed tracking)
// Content oracle (EXP-s289 diagnostic, on with task_info(39)): with the EXP-s251 test patterns on the sensors
// (rolling colour bars, cam1 negative) column 20 of the 320 x 240 frame is a plateau of 255 on cam0 and of 0
// on cam1.  Counts, per offered frame, the label as it arrives against that content.
volatile uint32_t s_or_on = 0;
uint32_t s_or_cam[2] = {0, 0}, s_or_mixed = 0, s_or_wrong = 0, s_or_flips = 0, s_or_last_wrong = 0;
// Last 64 frames offered while the oracle is on: sensor frame count (low 16 bits) | label << 16 | content << 17
// | FreeRTOS tick (low 12 bits) << 20.  Stops 12 frames after the first change between right and wrong.
uint32_t s_or_ring[64], s_or_head = 0, s_or_stop = 0xFFFFFFFFu;
constexpr int kChgN = 300;                         // 20 x 15 samples of the 160 x 120 frame
uint8_t s_chg_prev[kChgN];
uint32_t s_chg_last = 0, s_chg_frames = 0, s_chg_lt[3] = {0, 0, 0};   // mean change x 100; frames below 1.5 / 2.5 / 4 grey levels
sentai_relief_pose_t s_last_pose = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // last pose given to the solver (debug read-out)
float s_yaw0 = -0.126f;                            // start value of the heading correction (rad)

volatile uint32_t s_pushed = 0, s_drops = 0, s_no_pose = 0, s_errors = 0;
volatile uint32_t s_solves = 0, s_solve_us_sum = 0, s_solve_us_max = 0, s_solve_us_last = 0, s_queue_max = 0;
volatile uint32_t s_cpu_us_sum = 0;                // CPU time of this task inside the keyframe solves (run-time counter)

uint32_t clock_us() { return static_cast<uint32_t>(coralmicro::TimerMicros()); }

// CPU time this task has used so far (us), from the FreeRTOS run-time counter.  The counter is brought up to
// date when the task is switched out, so a difference of two readings is the CPU time between them, short of
// the difference of the two partly run time slices (at most one tick).
uint32_t own_cpu_us() {
    TaskStatus_t ts;
    memset(&ts, 0, sizeof(ts));
    vTaskGetInfo(nullptr, &ts, pdFALSE, eRunning);
    return static_cast<uint32_t>(ts.ulRunTimeCounter);
}

// Camera label guard.  The two sensors share one CSI through a multiplexer and every frame carries a label
// (0 nadir, 1 forward) set by the camera driver.  On this board the labels were seen exchanged for minutes at
// a time (EXP-s289, 2026-12-07: six of fourteen flights; recorded flight g2 shows the forward view under label
// 0 and the vignette of each lens moving with the picture; cf. EXP-s246 / s251).  With exchanged labels no
// pair of either camera can be tracked, which is how it is recognised here: after kSwapKeys0 keyframes of
// camera 0 in a row without a single usable pair (and kSwapKeys1 of the forward camera, when it is on) the
// two labels are exchanged for the frames that follow.  A wrong guess corrects itself the same way.  This is
// a guard in the consumer, not a repair of the labels: the count is reported so that it is seen.  It is the
// slow path (about 25 s) for labels that are wrong from the start; a change in flight is caught on its frame
// by label_guard_frame.
void swap_guard() {
    if (s_fail0 < kSwapKeys0 || (s_div1 != 0u && s_fail1 < kSwapKeys1)) return;
    __atomic_store_n(&s_swap, s_swap ^ 1u, __ATOMIC_RELEASE);
    s_swaps = s_swaps + 1u;
    s_fail0 = 0; s_fail1 = 0;
}

void process_one(uint32_t slot) {
    sentai_relief_stats_t before, after;
    memset(&before, 0, sizeof(before));
    memset(&after, 0, sizeof(after));
    (void)sentai_relief_get_stats(&before);          // fails only before init; the push below reports that
    const uint32_t c0 = own_cpu_us();
    const uint64_t t0 = coralmicro::TimerMicros();
    const int rc = sentai_relief_push(s_in + slot * kFrame, &s_in_pose[slot]);
    const uint32_t us = static_cast<uint32_t>(coralmicro::TimerMicros() - t0);
    (void)sentai_relief_get_stats(&after);
    if (rc < 0) {
        s_errors = s_errors + 1u;
    } else if (after.pairs_tried != before.pairs_tried) {   // a keyframe was solved
        s_solves = s_solves + 1u;
        s_solve_us_sum = s_solve_us_sum + us;
        s_cpu_us_sum = s_cpu_us_sum + (own_cpu_us() - c0);
        s_solve_us_last = us;
        if (us > s_solve_us_max) s_solve_us_max = us;
    }
    // A keyframe counts against the labels only when the tracking itself failed on its pairs (a turn on the
    // spot or a hover fails them for want of a baseline and says nothing about the labels).
    if (rc >= 0 && after.pairs_used != before.pairs_used) {
        s_fail0 = 0;
    } else if (rc >= 0 && after.pairs_lk_fail >= before.pairs_lk_fail + kSwapMinTried) {
        s_fail0 = s_fail0 + 1u;
        swap_guard();
    }
    s_pushed = s_pushed + 1u;
}

// One forward-camera frame: resample, push into context 1, back to context 0 (which the readers expect).
void process_fwd(uint32_t slot) {
    if (sentai_relief_select(1) != SENTAI_RELIEF_OK) { s_errors = s_errors + 1u; return; }
    sentai_relief_stats_t before, after;
    memset(&before, 0, sizeof(before));
    memset(&after, 0, sizeof(after));
    (void)sentai_relief_get_stats(&before);
    const uint32_t c0 = own_cpu_us();
    const uint64_t t0 = coralmicro::TimerMicros();
    sentai_relief_pose_t pose = s_in1_pose[slot];
    sentai_relief_rectify_fwd(s_in1 + slot * kFrame1, pose.roll, pose.pitch, kFwdModel, kFwdNear, kFwdFar, s_rect);
    s_rect_us_sum = s_rect_us_sum + static_cast<uint32_t>(coralmicro::TimerMicros() - t0);
    pose.roll = 0.0f; pose.pitch = 0.0f;             // taken out by the resampling
    const int rc = sentai_relief_push(s_rect, &pose);
    const uint32_t us = static_cast<uint32_t>(coralmicro::TimerMicros() - t0);
    (void)sentai_relief_get_stats(&after);
    if (rc < 0) {
        s_errors = s_errors + 1u;
    } else if (after.pairs_tried != before.pairs_tried) {
        s_solves1 = s_solves1 + 1u;
        s_solve_us_sum1 = s_solve_us_sum1 + us;
        s_cpu_us_sum1 = s_cpu_us_sum1 + (own_cpu_us() - c0);
    }
    if (rc >= 0 && after.pairs_used != before.pairs_used) {
        s_fail1 = 0;
    } else if (rc >= 0 && after.pairs_lk_fail >= before.pairs_lk_fail + kSwapMinTried) {
        s_fail1 = s_fail1 + 1u;
    }
    s_pushed1 = s_pushed1 + 1u;
    (void)sentai_relief_select(0);
}

void relief_task(void*) {
    for (;;) {
        (void)xSemaphoreTake(s_sem, pdMS_TO_TICKS(1000));
        for (uint32_t n = 0; n < kQueue; ++n) {      // at most one queue length per wake-up, cameras in turn
            const uint32_t get = __atomic_load_n(&s_get, __ATOMIC_ACQUIRE);
            const uint32_t get1 = __atomic_load_n(&s_get1, __ATOMIC_ACQUIRE);
            const bool have0 = get != __atomic_load_n(&s_put, __ATOMIC_ACQUIRE);
            const bool have1 = get1 != __atomic_load_n(&s_put1, __ATOMIC_ACQUIRE);
            if (!have0 && !have1) break;
            __atomic_store_n(&s_solving, 1u, __ATOMIC_RELEASE);
            if (have0) {
                process_one(get % kQueue);
                __atomic_store_n(&s_get, get + 1u, __ATOMIC_RELEASE);
            }
            if (have1) {
                process_fwd(get1 % kQueue1);
                __atomic_store_n(&s_get1, get1 + 1u, __ATOMIC_RELEASE);
            }
            __atomic_store_n(&s_solving, 0u, __ATOMIC_RELEASE);
        }
    }
}

// Camera label guard, fast path (idea: AgentNeon, agent2/g2_swap_detector; own implementation, checked with
// label_swap_check.py on eight recorded flights: all 5 changes of g2 and both of s2 found on the frame they
// happen, none in 38 000 frames of six clean flights, largest ratio there 1.5 against 3.0 for the weakest
// real change).  A frame is compared with the last frame of its own label and with the last frame of the
// other label.  Just after the labels were exchanged it looks like the other camera's last frame (the two
// cameras see different things, each changes little in one frame time).  When both cameras say so in turn,
// the labels are exchanged from this frame on.  Returns the label to use.  Called for every frame of both
// cameras, PrepTask only.  Cost: 1200 byte reads and two sums of 300 differences.
int label_guard_frame(int cam, const uint8_t* luma) {
    uint8_t t[kThN];
    for (int i = 0; i < kThN; ++i) {
        const uint8_t* p = luma + (6 + 16 * (i / 20)) * 320 + 6 + 16 * (i % 20);
        t[i] = static_cast<uint8_t>((static_cast<uint32_t>(p[0]) + p[1] + p[320] + p[321] + 2u) >> 2);
    }
    if (!s_th_have[0] || !s_th_have[1]) {
        memcpy(s_th_prev[cam], t, kThN); s_th_have[cam] = true;
        return cam;
    }
    uint32_t own = 0, other = 0;
    for (int i = 0; i < kThN; ++i) {
        const int a = static_cast<int>(t[i]) - static_cast<int>(s_th_prev[cam][i]);
        const int b = static_cast<int>(t[i]) - static_cast<int>(s_th_prev[1 - cam][i]);
        own += static_cast<uint32_t>(a < 0 ? -a : a); other += static_cast<uint32_t>(b < 0 ? -b : b);
    }
    if (own > 2u * other && own > static_cast<uint32_t>(kThN)) {   // more than twice as far from its own label, and more than noise
        if (s_th_susp[1 - cam]) {                                  // the other camera said the same on its last frame
            __atomic_store_n(&s_swap, s_swap ^ 1u, __ATOMIC_RELEASE);
            s_swaps = s_swaps + 1u; s_swaps_seen = s_swaps_seen + 1u;
            if (g_cam_isrlog_stop_at == 0xFFFFFFFFu) g_cam_isrlog_stop_at = g_cam_isrlog_head + 24u;   // keep the camera interrupt trace around this change
            s_fail0 = 0; s_fail1 = 0;
            memcpy(s_th_prev[cam], s_th_cand[1 - cam], kThN);      // the frame held back belongs to this label
            memcpy(s_th_prev[1 - cam], t, kThN);                   // and this frame to the other one
            s_th_susp[0] = false; s_th_susp[1] = false;
            return 1 - cam;
        }
        memcpy(s_th_cand[cam], t, kThN); s_th_susp[cam] = true;    // held back until the other camera has spoken
        return cam;
    }
    if (s_th_susp[1 - cam]) { memcpy(s_th_prev[1 - cam], s_th_cand[1 - cam], kThN); s_th_susp[1 - cam] = false; }   // it was alone: no change
    s_th_susp[cam] = false;
    memcpy(s_th_prev[cam], t, kThN);
    return cam;
}

// Pose held kPoseLagMs before `now_ms`, interpolated between the two history entries around that time
// (entries carry the time the pose was received).  False when the history does not bracket it within
// kPoseGapMs.  Picking the nearest entry instead cost 0.02 AUC in turns (EXP-s289, flight r4).
bool pose_at_lag(uint32_t now_ms, sentai_relief_pose_t* out) {
    const uint32_t want = now_ms - kPoseLagMs;
    const uint32_t n = s_hist_n < static_cast<uint32_t>(kPoseHist) ? s_hist_n : static_cast<uint32_t>(kPoseHist);
    int ib = -1, ia = -1;                              // newest entry at or before `want`, oldest entry after it
    uint32_t db = 0xFFFFFFFFu, da = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; ++i) {
        const int32_t d = static_cast<int32_t>(s_hist[i].tick_ms - want);
        if (d <= 0) { if (static_cast<uint32_t>(-d) < db) { db = static_cast<uint32_t>(-d); ib = static_cast<int>(i); } }
        else if (static_cast<uint32_t>(d) < da) { da = static_cast<uint32_t>(d); ia = static_cast<int>(i); }
    }
    if (ib < 0 || db > kPoseGapMs) return false;
    const sentai_relief_pose_t& a = s_hist[ib].p;
    if (ia < 0 || da > kPoseGapMs) {                   // nothing newer: use the older one if it is close enough
        if (db > kPoseGapMs / 2u) return false;
        *out = a; return true;
    }
    const sentai_relief_pose_t& b = s_hist[ia].p;
    const float w = static_cast<float>(db) / static_cast<float>(db + da);
    float dyaw = b.yaw - a.yaw;                        // shortest way round
    if (dyaw > 3.14159265f) dyaw -= 6.28318531f; else if (dyaw < -3.14159265f) dyaw += 6.28318531f;
    out->n = a.n + w * (b.n - a.n); out->e = a.e + w * (b.e - a.e); out->alt = a.alt + w * (b.alt - a.alt);
    out->roll = a.roll + w * (b.roll - a.roll); out->pitch = a.pitch + w * (b.pitch - a.pitch);
    out->yaw = a.yaw + w * dyaw;
    return true;
}

}  // namespace

extern "C" {

// Start (or restart the map).  div = d0 + 16 * d1: every d0-th frame of camera 0 goes to the solver, and
// every d1-th frame of the forward camera (d1 = 0: forward camera off).  The grid is centred on the current
// PX4 position.  Returns 0, -2 (no task), -4 (no memory), -5 / -6 (solver refused the set-up).
int sentai_relief_task_start(int div_arg) {
    const int div = div_arg & 15, div1 = (div_arg >> 4) & 15;
    if (__atomic_load_n(&s_active, __ATOMIC_ACQUIRE) != 0u) return 0;
    if (!s_sem) s_sem = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    if (!s_task && s_sem) {
        s_task = xTaskCreateStatic(relief_task, "sentai_relief", kStackWords, nullptr,
                                   tskIDLE_PRIORITY + 1, s_stack, &s_tcb);
    }
    if (!s_task || !s_sem) return -2;
    // The arena (1.5 MB) does not fit the static SDRAM budget; taken from the newlib heap once and kept.
    if (!s_arena) s_arena = malloc(sentai_relief_arena_bytes());
    if (!s_in) s_in = static_cast<uint8_t*>(malloc(kQueue * kFrame));
    if (!s_arena || !s_in) return -4;
    if (div1 > 0) {                                  // forward camera: second context, raw queue, one resampled frame
        if (!s_arena1) s_arena1 = malloc(sentai_relief_arena_bytes());
        if (!s_in1) s_in1 = static_cast<uint8_t*>(malloc(kQueue1 * kFrame1));
        if (!s_rect) s_rect = static_cast<uint8_t*>(malloc(kFrame));
        if (!s_arena1 || !s_in1 || !s_rect) return -4;
    }
    sentai_link_pose_t p;
    memset(&p, 0, sizeof(p));
    const bool have = sentai_link_get_pose(&p) == 1 && p.have_lpos;
    const float half = 0.5f * SENTAI_RELIEF_GRID * SENTAI_RELIEF_CELL_M;
    // Cell edges on whole multiples of the cell size in world coordinates, so maps of different flights (and
    // the truth grid of the scorer) line up cell on cell.
    auto snap = [](float v) { return floorf(v / SENTAI_RELIEF_CELL_M) * SENTAI_RELIEF_CELL_M; };
    s_n0 = snap(have ? p.x : 0.0f) - half; s_e0 = snap(have ? p.y : 0.0f) - half;
    if (sentai_relief_init(s_arena, sentai_relief_arena_bytes(), s_n0, s_e0) != SENTAI_RELIEF_OK) return -5;
    // Dense obstacle evidence (plane sweep, nadir camera): its work area is taken once and kept.
    if (s_dense_on) {
        if (!s_dense) s_dense = malloc(sentai_relief_dense_bytes());
        if (!s_dense) return -4;
        if (sentai_relief_set_dense(s_dense, sentai_relief_dense_bytes()) != SENTAI_RELIEF_OK) return -5;
    }
    // Nadir camera: optical-centre offset (320x240 px) estimated from flights r4 / s4 / f1 with the PX4 level
    // offsets at zero (AgentNeon; host check on r4, r7: +0.01 AUC).  Changes when SENS_BOARD_*_OFF change.
    if (sentai_relief_set_camera(0.5607f, 0.4205f, 8.37f, -1.54f) != SENTAI_RELIEF_OK) return -5;
    // Heading correction: the solver estimates it from the image; it starts from the last value it reached
    // (first start after boot: -7.2 deg, measured on four flights of this rig).
    if (sentai_relief_set_yaw_offset(s_yaw0) != SENTAI_RELIEF_OK) return -5;
    sentai_relief_set_clock(clock_us);
    if (div1 > 0) {
        float ku = 0.0f, kv = 0.0f, uo = 0.0f;
        sentai_relief_fwd_view(kFwdNear, kFwdFar, &ku, &kv, &uo);
        if (sentai_relief_add_camera(s_arena1, sentai_relief_arena_bytes()) != SENTAI_RELIEF_OK || sentai_relief_select(1) != SENTAI_RELIEF_OK ||
            sentai_relief_set_camera(ku, kv, uo, 0.0f) != SENTAI_RELIEF_OK || sentai_relief_set_max_yaw_change(kFwdMaxYaw) != SENTAI_RELIEF_OK ||
            sentai_relief_select(0) != SENTAI_RELIEF_OK) return -6;
    }
    s_div1 = static_cast<uint32_t>(div1); s_frame_no1 = 0;
    s_pushed1 = 0; s_drops1 = 0; s_no_pose1 = 0; s_solves1 = 0; s_solve_us_sum1 = 0; s_cpu_us_sum1 = 0; s_rect_us_sum = 0;
    __atomic_store_n(&s_put1, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&s_get1, 0u, __ATOMIC_RELEASE);
    s_div = (div < 1) ? 1u : static_cast<uint32_t>(div);
    s_frame_no = 0; s_hist_n = 0;
    s_pushed = 0; s_drops = 0; s_no_pose = 0; s_errors = 0;
    s_chg_frames = 0; s_chg_lt[0] = 0; s_chg_lt[1] = 0; s_chg_lt[2] = 0;
    s_swaps = 0; s_swaps_seen = 0; s_fail0 = 0; s_fail1 = 0;
    s_th_have[0] = false; s_th_have[1] = false; s_th_susp[0] = false; s_th_susp[1] = false;      // (s_swap is kept: the labels stay as they were found)
    s_solves = 0; s_solve_us_sum = 0; s_solve_us_max = 0; s_solve_us_last = 0; s_cpu_us_sum = 0; s_queue_max = 0;
    __atomic_store_n(&s_put, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&s_get, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&s_active, 1u, __ATOMIC_RELEASE);
    return 0;
}

// Stop feeding the solver.  The map stays readable.  Waits (bounded) for a solve in progress; -3 if it is
// still running after 3 s.
// World north (axis 0) or east (axis 1) of the grid corner, in cm.
int sentai_relief_task_origin_cm(int axis) { return static_cast<int>(lrintf((axis == 0 ? s_n0 : s_e0) * 100.0f)); }

// Debug read-outs (what = 0: heading correction of the nadir camera in 0.01 deg; 1: mean heading error still
// seen in 0.01 deg; 2 / 3 / 4: landing pad north cm / east cm / side cm, pad computed at what = 2 with the
// current PX4 position as reference).  The pad call walks the whole map (tens of ms): from the REPL, not from a
// control loop.
__attribute__((section(".sdram_text"), noinline)) int sentai_relief_task_info(int what) {
    static float pad_n = 0.0f, pad_e = 0.0f;
    static int pad_side = 0;
    sentai_relief_stats_t st;
    memset(&st, 0, sizeof(st));
    if (what == 0 || what == 1) {
        if (sentai_relief_get_stats(&st) != SENTAI_RELIEF_OK) return 0;
        if (what == 0) return static_cast<int>(lrintf(st.yaw_off * 5729.578f));
        return st.yaw_err_n > 0u ? static_cast<int>(lrintf(st.yaw_err_sum / static_cast<float>(st.yaw_err_n) * 5729.578f)) : 0;
    }
    if (what == 2) {
        sentai_link_pose_t p;
        memset(&p, 0, sizeof(p));
        const bool have = sentai_link_get_pose(&p) == 1 && p.have_lpos;
        pad_side = sentai_relief_pick_pad(have ? p.x : 0.0f, have ? p.y : 0.0f, &pad_n, &pad_e);
        if (pad_side < 0) pad_side = 0;
        return static_cast<int>(lrintf(pad_n * 100.0f));
    }
    if (what == 3) return static_cast<int>(lrintf(pad_e * 100.0f));
    if (what == 4) return static_cast<int>(lrintf(static_cast<float>(pad_side) * SENTAI_RELIEF_CELL_M * 100.0f));
    if (what == 5) {                                // time of the dense evidence, last keyframe (us), camera 0
        return sentai_relief_get_stats(&st) == SENTAI_RELIEF_OK ? static_cast<int>(st.us_dense) : 0;   // (0 while the forward camera is being solved)
    }
    if (what >= 9 && what <= 13) {                  // why pairs were dropped (camera being solved): tracking, plane, scale, below-ground, frames skipped
        if (sentai_relief_get_stats(&st) != SENTAI_RELIEF_OK) return -1;
        const uint32_t v[5] = {st.pairs_lk_fail, st.pairs_h_fail, st.pairs_scale_fail, st.pairs_neg_fail, st.frames_skipped};
        return static_cast<int>(v[what - 9]);
    }
    if (what == 27) return static_cast<int>(s_swaps_seen);   // exchanges found by the pictures
    if (what == 41) return static_cast<int>(s_or_head);
    if (what == 42) return s_or_stop == 0xFFFFFFFFu ? -1 : static_cast<int>(s_or_stop);
    if (what >= 500 && what < 564) return static_cast<int>(s_or_ring[what - 500]);
    if (what == 39) { s_or_on = 1u; return 1; }     // content oracle on (test patterns must be on the sensors)
    if (what >= 35 && what <= 38) {                 // oracle: frames with cam0 content + cam1 content, mixed, label wrong, changes between right and wrong
        const uint32_t v[4] = {s_or_cam[0] + s_or_cam[1], s_or_mixed, s_or_wrong, s_or_flips};
        return static_cast<int>(v[what - 35]);
    }
    if (what == 32) return static_cast<int>(g_cam_isrlog_head);
    if (what == 33) return g_cam_isrlog_stop_at == 0xFFFFFFFFu ? -1 : static_cast<int>(g_cam_isrlog_stop_at);
    if (what == 34) { g_cam_isrlog_stop_at = 0xFFFFFFFFu; return 0; }               // arm the trace again
    if (what >= 200 && what < 456) {                // trace entry (what - 200) / 2: time (even), packed word (odd)
        const int i = (what - 200) >> 1;
        return static_cast<int>((what & 1) != 0 ? g_cam_isrlog_info[i] : g_cam_isrlog_ts[i]);
    }
    if (what >= 28 && what <= 31) {                 // camera driver (EXP-s289 diagnostic): frames whose queue label equals / differs from the MUX owner at push, frames pushed, sensor frames
        const uint32_t v[4] = {g_cam_lbl_same, g_cam_lbl_diff, g_cam_csi_hook_fires, g_camera_sensor_frames};
        return static_cast<int>(v[what - 28]);
    }
    if (what >= 23 && what <= 26) {                 // camera label guard: times exchanged, exchanged now, failed keyframes in a row (0, 1)
        const uint32_t v[4] = {s_swaps, __atomic_load_n(&s_swap, __ATOMIC_ACQUIRE), s_fail0, s_fail1};
        return static_cast<int>(v[what - 23]);
    }
    if (what >= 18 && what <= 22) {                 // picture change between frames: last (x100), frames below 1.5 / 2.5 / 4 levels, frames
        const uint32_t v[5] = {s_chg_last, s_chg_lt[0], s_chg_lt[1], s_chg_lt[2], s_chg_frames};
        return static_cast<int>(v[what - 18]);
    }
    if (what >= 14 && what <= 17) {                 // last pose given to the solver: north, east, height (cm), yaw (0.01 deg); torn reads possible
        const float v[4] = {s_last_pose.n * 100.0f, s_last_pose.e * 100.0f, s_last_pose.alt * 100.0f, s_last_pose.yaw * 5729.578f};
        return static_cast<int>(lrintf(v[what - 14]));
    }
    if (what == 6) return s_dense_on ? 1 : 0;
    if (what == 7 || what == 8) { s_dense_on = (what == 8); return s_dense_on ? 1 : 0; }
    if (what >= 1000 && what < 1000 + SENTAI_RELIEF_GRID * SENTAI_RELIEF_GRID) {     // dense evidence of a cell: mean margin * 1000, -1 = not seen
        float mean = 0.0f;
        int n = 0;
        const int c = what - 1000;
        if (sentai_relief_residual(c / SENTAI_RELIEF_GRID, c % SENTAI_RELIEF_GRID, &mean, &n) != SENTAI_RELIEF_OK || n < 20) return -1;
        return static_cast<int>(lrintf(mean * 1000.0f));
    }
    return 0;
}

int sentai_relief_task_stop(void) {
    __atomic_store_n(&s_active, 0u, __ATOMIC_RELEASE);
    for (uint32_t waited = 0; waited < 3000u; waited += 20u) {
        if (__atomic_load_n(&s_solving, __ATOMIC_ACQUIRE) == 0u) {
            sentai_relief_stats_t st;                  // solver idle: the nadir context is the selected one
            memset(&st, 0, sizeof(st));
            if (sentai_relief_get_stats(&st) == SENTAI_RELIEF_OK && st.keyframes > 40u) s_yaw0 = st.yaw_off;   // keep what this flight learned
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return -3;
}

// Called by PrepTask for every 320x240 luma frame it produced.  Never blocks.
void sentai_relief_offer(int cam, uint32_t seq, const uint8_t* luma) {
    (void)seq;
    if ((cam != 0 && cam != 1) || !luma) return;
    if (__atomic_load_n(&s_active, __ATOMIC_ACQUIRE) == 0u) return;
    if (s_or_on != 0u) {                            // content oracle, on the label as it arrives
        int hi = 0, lo = 0;
        for (int r = 4; r < 240; r += 8) { const uint8_t x = luma[r * 320 + 20]; hi += x > 200 ? 1 : 0; lo += x < 55 ? 1 : 0; }
        const int c = hi >= 24 ? 0 : (lo >= 24 ? 1 : 2);
        if (c == 2) { s_or_mixed = s_or_mixed + 1u; }
        else {
            const uint32_t wrong = (c != cam) ? 1u : 0u;
            s_or_cam[c] = s_or_cam[c] + 1u; s_or_wrong = s_or_wrong + wrong;
            if (wrong != s_or_last_wrong) {
                s_or_flips = s_or_flips + 1u; s_or_last_wrong = wrong;
                if (s_or_stop == 0xFFFFFFFFu) s_or_stop = s_or_head + 12u;
                if (g_cam_isrlog_stop_at == 0xFFFFFFFFu) g_cam_isrlog_stop_at = g_cam_isrlog_head + 24u;
            }
        }
        if (s_or_head < s_or_stop) {
            s_or_ring[s_or_head & 63u] = (g_camera_sensor_frames & 0xFFFFu) | (static_cast<uint32_t>(cam & 1) << 16) | (static_cast<uint32_t>(c) << 17)
                                         | ((static_cast<uint32_t>(xTaskGetTickCount()) & 0xFFFu) << 20);
            s_or_head = s_or_head + 1u;
        }
    }
    if (__atomic_load_n(&s_swap, __ATOMIC_ACQUIRE) != 0u) cam = 1 - cam;   // camera label guard (swap_guard)
    cam = label_guard_frame(cam, luma);
    const uint32_t now_ms = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (cam == 1) {                                  // forward camera: raw frame into its queue (pose history is fed by camera 0)
        if (s_div1 == 0u) return;
        const uint32_t fn1 = s_frame_no1++;
        if ((fn1 % s_div1) != 0u) return;
        const uint32_t put1 = __atomic_load_n(&s_put1, __ATOMIC_ACQUIRE);
        if (put1 - __atomic_load_n(&s_get1, __ATOMIC_ACQUIRE) >= kQueue1) { s_drops1 = s_drops1 + 1u; return; }
        sentai_relief_pose_t pose1;
        if (!pose_at_lag(now_ms, &pose1)) { s_no_pose1 = s_no_pose1 + 1u; return; }
        memcpy(s_in1 + (put1 % kQueue1) * kFrame1, luma, kFrame1);
        s_in1_pose[put1 % kQueue1] = pose1;
        __atomic_store_n(&s_put1, put1 + 1u, __ATOMIC_RELEASE);
        (void)xSemaphoreGive(s_sem);
        return;
    }
    sentai_link_pose_t p;
    memset(&p, 0, sizeof(p));
    if (sentai_link_get_pose(&p) == 1 && p.have_lpos && p.have_att && (now_ms - p.t_ms) <= kPoseMaxAgeMs) {
        const bool same = s_hist_n != 0u && s_hist[(s_hist_n - 1u) % static_cast<uint32_t>(kPoseHist)].tick_ms == p.t_ms;
        if (!same) {                                   // one entry per pose received, not per frame
            pose_rec_t& r = s_hist[s_hist_n % static_cast<uint32_t>(kPoseHist)];
            r.tick_ms = p.t_ms;                        // time the pose arrived, not the frame time
            r.p.n = p.x; r.p.e = p.y;
            r.p.alt = p.home_set ? -(p.z - p.home_z) : p.rel_alt;   // same rule as the nav task
            r.p.roll = p.roll; r.p.pitch = p.pitch; r.p.yaw = p.yaw;
            s_hist_n = s_hist_n + 1u;
        }
    }
    const uint32_t fn = s_frame_no++;
    if ((fn % s_div) != 0u) return;
    const uint32_t put = __atomic_load_n(&s_put, __ATOMIC_ACQUIRE);
    const uint32_t fill = put - __atomic_load_n(&s_get, __ATOMIC_ACQUIRE);
    if (fill >= kQueue) { s_drops = s_drops + 1u; return; }
    sentai_relief_pose_t pose;
    if (!pose_at_lag(now_ms, &pose)) { s_no_pose = s_no_pose + 1u; return; }
    sentai_relief_downsample2(luma, s_in + (put % kQueue) * kFrame);
    s_in_pose[put % kQueue] = pose;
    s_last_pose = pose;
    {   // Rig health: how much the picture changed since the last frame given to the solver (300 samples).
        // A picture that stands still while the pose moves means the display did not follow (stuttering
        // simulator on the optical rig), and no pair of such frames can be tracked.
        const uint8_t* d = s_in + (put % kQueue) * kFrame;
        uint32_t sad = 0;
        for (int i = 0; i < kChgN; ++i) {
            const uint8_t v = d[(4 + 8 * (i / 20)) * SENTAI_RELIEF_W + 4 + 8 * (i % 20)];
            sad += static_cast<uint32_t>(v > s_chg_prev[i] ? v - s_chg_prev[i] : s_chg_prev[i] - v);
            s_chg_prev[i] = v;
        }
        s_chg_last = sad * 100u / static_cast<uint32_t>(kChgN);
        s_chg_frames = s_chg_frames + 1u;
        if (s_chg_last < 150u) s_chg_lt[0] = s_chg_lt[0] + 1u;
        if (s_chg_last < 250u) s_chg_lt[1] = s_chg_lt[1] + 1u;
        if (s_chg_last < 400u) s_chg_lt[2] = s_chg_lt[2] + 1u;
    }
    if (fill + 1u > s_queue_max) s_queue_max = fill + 1u;
    __atomic_store_n(&s_put, put + 1u, __ATOMIC_RELEASE);
    (void)xSemaphoreGive(s_sem);                     // fails only when already given: the task is about to run
}

// out[0..19] = active, frames pushed, drops, no_pose, errors | largest queue fill << 16, keyframe solves, mean solve us, max solve us,
//              last solve us, mean CPU us of this task per solve, keyframes with points, pairs used, pairs tried,
//              points, corners of the last keyframe, neighbours of the last keyframe,
//              last keyframe stage times in us: corners, warp + pyramid, tracking, plane fit
void sentai_relief_task_stats(uint32_t* out20) {
    uint32_t* out16 = out20;
    if (!out16) return;
    sentai_relief_stats_t st;
    memset(&st, 0, sizeof(st));
    (void)sentai_relief_get_stats(&st);              // all zero before the first start
    out16[0] = __atomic_load_n(&s_active, __ATOMIC_ACQUIRE);
    out16[1] = s_pushed; out16[2] = s_drops; out16[3] = s_no_pose; out16[4] = s_errors | (s_queue_max << 16);
    out16[5] = s_solves; out16[6] = (s_solves > 0u) ? (s_solve_us_sum / s_solves) : 0u;
    out16[7] = s_solve_us_max; out16[8] = s_solve_us_last;
    out16[9] = (s_solves > 0u) ? (s_cpu_us_sum / s_solves) : 0u;
    out16[10] = st.keyframes; out16[11] = st.pairs_used; out16[12] = st.pairs_tried; out16[13] = st.points;                        // (the largest queue fill is out[4] >> 16)
    out16[14] = st.last_corners; out16[15] = st.last_nb;
    out20[16] = st.us_corners; out20[17] = st.us_warp; out20[18] = st.us_track; out20[19] = st.us_plane;
}

// Forward camera: out[0..9] = frames pushed, drops, no_pose, keyframe solves, mean wall us per solve (with the
// resampling), mean CPU us per solve, mean resampling us per frame, keyframes with points, pairs used, pairs tried.
void sentai_relief_task_stats_fwd(uint32_t* out10) {
    if (!out10) return;
    sentai_relief_stats_t st;
    memset(&st, 0, sizeof(st));
    // The solver task may switch the context while this runs; the counters are then those of camera 0 for
    // this one reading (debug read-out only).
    if (s_div1 != 0u && sentai_relief_select(1) == SENTAI_RELIEF_OK) { (void)sentai_relief_get_stats(&st); (void)sentai_relief_select(0); }
    out10[0] = s_pushed1; out10[1] = s_drops1; out10[2] = s_no_pose1; out10[3] = s_solves1;
    out10[4] = (s_solves1 > 0u) ? (s_solve_us_sum1 / s_solves1) : 0u;
    out10[5] = (s_solves1 > 0u) ? (s_cpu_us_sum1 / s_solves1) : 0u;
    out10[6] = (s_pushed1 > 0u) ? (s_rect_us_sum / s_pushed1) : 0u;
    out10[7] = st.keyframes; out10[8] = st.pairs_used; out10[9] = st.pairs_tried;
}

}  // extern "C"
