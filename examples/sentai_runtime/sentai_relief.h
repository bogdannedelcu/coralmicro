// sentai_relief.h -- ground relief (height above the ground plane) from the nadir camera in motion.
//
// EXP-s287 / EXP-s289.  Method: plane + parallax (Irani & Anandan 1996) on sparse corners, star topology:
// corners of a keyframe are tracked (pyramid Lucas-Kanade, both ways) into up to SENTAI_RELIEF_MAX_NB earlier
// frames that were first warped by the pose prior; a RANSAC homography takes out the ground plane; what is
// left along the baseline is parallax, i.e. height.  One height per corner (Huber fit over the neighbours),
// accumulated in a per-cell height histogram.  Host reference with the same maths: experiments/
// s287_local_map_forgetting/m17_stream.py (derived from AgentNeon's m16).
//
// Plain C++, no OS, no heap, no I/O: all state lives in a caller-supplied arena (SDRAM on the board).  Not
// re-entrant: one context, one caller task.  Every loop is bounded by the SENTAI_RELIEF_* constants.
#ifndef SENTAI_RELIEF_H_
#define SENTAI_RELIEF_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENTAI_RELIEF_W 160
#define SENTAI_RELIEF_H 120
#define SENTAI_RELIEF_RING 32          // frames kept (keyframe + up to 31 earlier ones)
#define SENTAI_RELIEF_MAX_CORNERS 220
#define SENTAI_RELIEF_MAX_NB 10        // neighbours per keyframe
#define SENTAI_RELIEF_GRID 128         // cells per side
#define SENTAI_RELIEF_CELL_M 0.5f
#define SENTAI_RELIEF_BINS 44          // height histogram, 0.1 m bins from -0.8 m
#define SENTAI_RELIEF_BIN_M 0.1f
#define SENTAI_RELIEF_H_LO_M (-0.8f)

// Return codes of this module (negative = error).  Mapped to error_codes.csv when the task is wired in.
#define SENTAI_RELIEF_OK 0
#define SENTAI_RELIEF_E_ARG (-1)       // null pointer / arena too small / not initialised
#define SENTAI_RELIEF_E_POSE (-2)      // pose not finite

typedef struct {
    float n, e;                        // position, local north / east (m)
    float alt;                         // height above the take-off ground (m)
    float roll, pitch, yaw;            // rad
} sentai_relief_pose_t;

typedef struct {
    uint32_t frames;                   // frames kept
    uint32_t frames_skipped;           // frames not kept: moved too little since the last one
    uint32_t keyframes;                // keyframes that produced points
    uint32_t key_no_nb;                // keyframes skipped: fewer than 4 usable neighbours
    uint32_t key_no_corners;           // keyframes skipped: fewer than 25 corners
    uint32_t pairs_tried;
    uint32_t pairs_used;
    uint32_t pairs_lk_fail;            // fewer than 20 corners survived tracking
    uint32_t pairs_h_fail;             // homography inlier share below the limit
    uint32_t pairs_scale_fail;         // image shift / pose baseline ratio outside the limits
    uint32_t pairs_neg_fail;           // ground model sat on a crowd: too many corners below it
    uint32_t points;                   // corner heights accepted
    uint32_t points_off_grid;
    uint32_t cand_overflow;            // corner candidate list was full
    uint32_t last_corners;             // corners of the last keyframe
    uint32_t last_nb;                  // neighbours used by the last keyframe
    uint32_t us_corners, us_warp, us_track, us_plane;   // stage times of the last keyframe (needs set_clock)
    uint32_t us_dense;                 // dense obstacle evidence, last keyframe
    float yaw_err_sum;                 // sum over used pairs of the angle between the pose baseline and the image baseline (rad)
    uint32_t yaw_err_n;
    float yaw_off;                     // heading correction in use (rad), self-estimated from yaw_err
    float lag_sk, lag_skk, lag_ske, lag_se;   // regression of the heading error on the path curvature (pose time-stamp test)
    uint32_t lag_n;
} sentai_relief_stats_t;

// Bytes the arena must have.
size_t sentai_relief_arena_bytes(void);

// Take the arena and clear all state.  (n0, e0) is the world position of the grid corner (cell 0, 0).
int sentai_relief_init(void* arena, size_t bytes, float n0, float e0);

// Camera constants: ground metres per unit of normalised image coordinate at 1 m height (ku along the image
// u axis, kv along v), and the optical-centre offset in 320x240 pixels.  Defaults: 0.5607, 0.4205, 0, 0.
int sentai_relief_set_camera(float ku, float kv, float u_off_px, float v_off_px);

// Push one 160x120 luma frame with the pose valid at the time the frame was exposed.  Every 4th frame is a
// keyframe and is solved here (this is the expensive call).  Returns the number of points added (>= 0) or a
// negative error code.
int sentai_relief_push(const uint8_t* img160, const sentai_relief_pose_t* pose);

// Height of a cell at a percentile of its histogram (e.g. 90).  Returns 1 and writes *h_m when the cell has
// at least min_count points, 0 when it has not, negative on a bad argument.
int sentai_relief_cell(int gi, int gj, int pct, int min_count, float* h_m);

// Landing use of the map.  A cell is safe when it has at least 5 points, its 90th percentile is below 0.3 m,
// the dense evidence (when on) does not flag it, and each of its 4 neighbours was seen and is below 0.5 m
// (85th percentile).  Returns 1 / 0.
int sentai_relief_cell_safe(int gi, int gj);
// Centre (world north / east, m) of the largest square of safe cells, the nearest to (ref_n, ref_e) among
// equals.  Returns the side of the square in cells (0 = none), negative on a bad argument.  One caller at a time.
int sentai_relief_pick_pad(float ref_n, float ref_e, float* pad_n, float* pad_e);
// Extended landing pad query: optional search radius max_r (>0 m) around (ref_n, ref_e) and optional dynamic
// obstacle exclusion points extra_xy[2*n_extra] (e.g. live TPU pedestrians) kept clear by excl_r (>0 m).
int sentai_relief_pick_pad_ex(float ref_n, float ref_e, float max_r,
                              const float* extra_xy, int n_extra, float excl_r,
                              float* pad_n, float* pad_e);

// Raw histogram, SENTAI_RELIEF_GRID * SENTAI_RELIEF_GRID * SENTAI_RELIEF_BINS bytes (north, east, bin).
const uint8_t* sentai_relief_hist(void);

// Dense obstacle evidence (plane sweep on the ground model, nadir camera): optional, needs a work area of
// sentai_relief_dense_bytes().  Call set_dense after sentai_relief_init (null = off).  With it, a cell whose
// pixels match better above the ground than on it is not safe (sentai_relief_cell_safe).
size_t sentai_relief_dense_bytes(void);
int sentai_relief_set_dense(void* arena, size_t bytes);
// Evidence of a cell: mean margin (0 = ground matches best; obstacle from about 0.045) and the number of
// pixels that looked at the cell.  E_ARG when the dense evidence is off.
int sentai_relief_residual(int gi, int gj, float* mean, int* n);

int sentai_relief_get_stats(sentai_relief_stats_t* out);
// Read stats for camera `cam` (0 = nadir, 1 = forward) without mutating the selected context.
int sentai_relief_get_stats_cam(int cam, sentai_relief_stats_t* out);

// Optional microsecond clock (wrapping uint32) for the per-stage times in the stats.  Null = no timing.
void sentai_relief_set_clock(uint32_t (*now_us_fn)(void));

// Map export for the ground console (EXP-s289).  The grid is cut into chunks of SENTAI_RELIEF_CHUNK x
// SENTAI_RELIEF_CHUNK cells; a chunk is "dirty" when a point was added to it since it was last popped.
#define SENTAI_RELIEF_CHUNK 8
#define SENTAI_RELIEF_CHUNKS ((SENTAI_RELIEF_GRID / SENTAI_RELIEF_CHUNK) * (SENTAI_RELIEF_GRID / SENTAI_RELIEF_CHUNK))
#define SENTAI_RELIEF_OBSTACLE_M 0.4f  // cells at or above this height are sent as obstacle boxes

typedef struct {
    int16_t x0_dm, y0_dm, z0_dm;       // world north, east, up from the ground (decimetres)
    int16_t dx_dm, dy_dm, dz_dm;
    uint8_t cls;                       // 0 = ground seen free, 1 = obstacle
} sentai_relief_box_t;

// Take the next dirty chunk whose last export is at least min_gap_ms old (now_ms: caller's millisecond
// clock).  Cells with at least 2 points are exported at the 85th percentile (fewer false
// obstacle cells than the 90th at the same AUC, EXP-s289), merged along east into runs.
// Returns the number of boxes (0 = nothing to send), writes the chunk index and its corner (decimetres).
// May be called from another task than the solver: it only reads the histogram (a cell changing under the
// read gives at worst a height one bin off, corrected by the next export).
int sentai_relief_pop_dirty_chunk(uint32_t now_ms, uint32_t min_gap_ms, int* chunk_out, int16_t* bx_dm, int16_t* by_dm,
                                  sentai_relief_box_t* out, int max_out);

// --- Second camera (EXP-s289) -----------------------------------------------------------------------
// The forward camera goes through the same solver: each frame is first resampled into the view a nadir
// camera at the same position has of the ground ahead (sentai_relief_rectify_fwd), then pushed into its own
// context (own frame ring) that writes into the map of camera 0.  One caller task: select, then push.
//
// Add the context of camera 1 (arena of sentai_relief_arena_bytes(), after sentai_relief_init).
int sentai_relief_add_camera(void* arena, size_t bytes);
// Choose the camera (0 or 1) that set_camera / set_max_yaw_change / push / get_stats refer to.
int sentai_relief_select(int cam);
// Start value of the heading correction added to the pose yaw of the selected camera (rad, default 0); the
// solver then keeps estimating it from the image.
int sentai_relief_set_yaw_offset(float rad);
// Frame pairs whose yaw differs by more than this are not used (0 = no limit).  Needed for the forward view,
// where the ground far from the camera swings sideways in a turn.
int sentai_relief_set_max_yaw_change(float rad);
// Camera constants of the rectified forward view that spans f0 .. f1 heights ahead (pass to set_camera
// with v_off 0).
void sentai_relief_fwd_view(float f0, float f1, float* ku, float* kv, float* u_off_px);
// Resample a 320x240 forward-camera frame into that view (160x120), taking roll and pitch out; push it with
// roll = pitch = 0.  model[8] = sx, sy, cx, cy, tilt (rad, down from the horizon), roll about the axis (rad),
// mount yaw (rad), attitude gain (AgentNeon's cam-1 self-calibration without the radial term).
void sentai_relief_rectify_fwd(const uint8_t* src320, float roll, float pitch, const float* model, float f0, float f1, uint8_t* dst160);

// 2x2 box average, 320x240 -> 160x120.
void sentai_relief_downsample2(const uint8_t* src320, uint8_t* dst160);

// --- Relief background task API (sentai_relief_task.cc, unified under sentai.geom) -------------------
// Producer hook called from PrepTask (non-blocking).
void sentai_relief_offer(int cam, uint32_t seq, const uint8_t* luma);
// Start/stop the background relief solver task (div_arg = d0 + 16*d1).
int  sentai_relief_task_start(int div_arg);
int  sentai_relief_task_stop(void);
int  sentai_relief_task_running(void);
// Counters: out20 (cam 0 nadir) and out10 (cam 1 forward).
void sentai_relief_task_stats(uint32_t* out20);
void sentai_relief_task_stats_fwd(uint32_t* out10);
// Grid corner world north (axis=0) or east (axis=1) in cm.
int  sentai_relief_task_origin_cm(int axis);
// Diagnostic read-outs (0..27 and dense cell residuals 1000..17383).
int  sentai_relief_task_info(int what);
// Mutex-safe landing pad search (returns side in cells >= 0, or <0 on error/lock timeout).
int  sentai_relief_task_pick_pad(float ref_n, float ref_e, float max_r,
                                 const float* extra_xy, int n_extra, float excl_r,
                                 float* pad_n, float* pad_e, float* side_m);
// Mutex-safe single-cell height + landing-safety query (returns 1 if height valid, 0 if unseen, <0 on bad arg).
int  sentai_relief_task_cell(int gi, int gj, int pct, int min_count, float* h_m, int* safe_out);
// Query or set whether dense obstacle evidence is enabled on next start (enable < 0 = query only).
int  sentai_relief_task_dense(int enable);

// Runtime HIL/REAL profile + adaptive cadence configuration (sentai_relief_task.cc).
// mode: 0 = auto (from PX4 HEARTBEAT MAV_MODE_FLAG_HIL_ENABLED), 1 = force HIL, 2 = force REAL.
// Optional /sys/relief.ini on microSD overrides built-in [hil] / [real] / [common] defaults on start.
typedef struct {
    int      mode;             // 0=auto, 1=hil, 2=real
    int      active_profile;   // 1=hil, 0=real
    int      ini_loaded;       // 1 if /sys/relief.ini was loaded at last start
    int      adaptive;         // 1 = spatial + angular + min_gap gating; 0 = legacy fixed div
    uint32_t pose_lag_ms;      // image-to-pose lag (ms): HIL=250, REAL=25
    uint32_t min_gap_ms;       // minimum interval between accepted frames per cam (ms)
    float    step_min;         // spatial gate fraction of altitude (default 0.005)
    float    max_omega_dps;    // angular-rate reject threshold deg/s (0 = off, default 25.0)
    float    yaw_off_deg;      // initial nadir yaw offset deg (HIL=-7.2, REAL=0.0)
    float    cam0_u_off;       // nadir optical centre u offset px (HIL=8.37, REAL=0.0)
    float    cam0_v_off;       // nadir optical centre v offset px (HIL=-1.54, REAL=0.0)
    uint32_t spat_skips;       // frames skipped by spatial gate
    uint32_t ang_skips;        // frames skipped by angular-rate gate
    uint32_t gap_skips;        // frames skipped by min_gap_ms gate
} sentai_relief_cfg_t;

void sentai_relief_task_get_cfg(sentai_relief_cfg_t* out);
// Pass <0 (for ints) or NaN (for floats) to leave a field unchanged.
int  sentai_relief_task_set_cfg(int mode, int adaptive, int pose_lag_ms, int min_gap_ms,
                                float step_min, float max_omega_dps);

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_RELIEF_H_
