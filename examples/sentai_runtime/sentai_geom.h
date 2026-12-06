// sentai_geom.h -- C API for Native C++ Multi-Resolution 3D Voxel Engine (sentai.geom)
#ifndef SENTAI_GEOM_H_
#define SENTAI_GEOM_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int16_t gn;
    int16_t ge;
    float z0;
    float z1;
} sentai_geom_box_t;

typedef struct {
    int16_t gn;
    int16_t ge;
    float z_surf;
} sentai_geom_flat_t;

// Unified Sparse Chunk + 3D Greedy Box Merging AABB (decimeters = 0.1m resolution)
// cls: 0 = verified ground box, 1 = solid micro (0.5m proximity/wall/ped), 2 = solid macro (2.0m bldg/canopy)
typedef struct {
    int16_t x0_dm, y0_dm, z0_dm;
    int16_t dx_dm, dy_dm, dz_dm;
    uint8_t cls;
} sentai_geom_aabb_t;

typedef struct {
    int32_t nav_vox;
    int32_t nav_cols;
    int32_t land_haz;
    int32_t land_flat;
    uint32_t pairs_c0;
    uint32_t pairs_c1;
    float vis_agl;
    float z_surf;
} sentai_geom_stats_t;

void sentai_geom_clear(void);
void sentai_geom_clear_land(void);
void sentai_geom_reset_kf(void);

void sentai_geom_hx_clear(void);
int  sentai_geom_hx_push(int is_t2, float alt, float yaw, float lx, float ly,
                         float pitch, float roll, uint32_t* seq_out);
int  sentai_geom_hx_solve_step(int f2_idx, int* new_vox_out, float* dy_deg_out);
void sentai_geom_hx_counts(int* n1_out, int* n2_out);

int  sentai_geom_step(float alt, float lx, float ly, float yaw, float pitch, float roll,
                      uint32_t now_ms, int cam_mask,
                      int* hits_c0_out, int* hits_c1_out,
                      float* vis_agl_out, float* z_surf_out);

int  sentai_geom_pop_nav_dirty(sentai_geom_box_t* out, int max_out);
int  sentai_geom_all_nav_boxes(sentai_geom_box_t* out, int max_out);
int  sentai_geom_pop_land_dirty(sentai_geom_box_t* haz_out, int max_haz,
                                sentai_geom_flat_t* flt_out, int max_flt,
                                int* n_flt_out);

// SOTA Sparse Bitmask Chunk + 3D Greedy Box Merging export API (atomic per chunk cid):
// Returns number of merged AABB boxes for one dirty chunk (0 if none dirty).
int  sentai_geom_pop_dirty_chunk(uint16_t* cid_out, sentai_geom_aabb_t* out, int max_out);
// Cursor iterator over ALL active chunks (start *cursor = 0; returns box count, <0 when done).
int  sentai_geom_all_chunks_next(int* cursor, uint16_t* cid_out, sentai_geom_aabb_t* out, int max_out);
int  sentai_geom_chunk_meta(uint16_t cid, int16_t* bx_dm, int16_t* by_dm, int16_t* bz_dm, int16_t* step_dm);
void sentai_geom_chunk_counts(int* macro_chunks_out, int* micro_chunks_out);

void sentai_geom_stats(sentai_geom_stats_t* st);
// Sum of the cam0 and cam1 processed-pair counters; lock-free change detector.
uint32_t sentai_geom_pairs_total(void);

// cam0 residual layer (0.5 m cells): number of frame pairs fused, and a cursor over all landing cells for
// offline evaluation (start *cursor = 0; returns the cell class 0 unknown / 1 obstacle / 2 flat, <0 when done).
uint32_t sentai_geom_resid_pairs(int cam_id);
// EXP-s287: seconds since cell (gn, ge) was last observed; -1 = no such cell in the window.
int  sentai_geom_land_age_s(int16_t gn, int16_t ge);
// EXP-s287: conservative site choice (unknown / stale / obstacle = unsafe); 1 = site found, clr = verified clearance.
int  sentai_geom_pick_pad_safe(float cx, float cy, float max_r, float* px_out, float* py_out, float* clr_out, float* zsurf_out);
int  sentai_geom_dbg_land_next(int* cursor, int16_t* gn, int16_t* ge, uint16_t* res_n, uint16_t* res_mean_q4,
                               uint16_t* obs_votes, uint16_t* flat_votes);

int  sentai_geom_fwd_hazard(float lx, float ly, float alt, float yaw,
                            float lookahead_m, float half_w_m,
                            float* dist_out, float* z0_out, float* z1_out);

void sentai_geom_pick_pad(float cx, float cy, float max_r,
                          const float* extra_xy, int n_extra,
                          float* px_out, float* py_out, float* clr_out, float* zsurf_out);

// NASA JPL Closed-Loop Coverage Verification APIs:
//   - land_cov: 8-sector (45 deg) real observed coverage around (cx, cy); returns popcount 0..8
//   - hx_cov  : 18-sector (20 deg) real yaw-matched stereo pair coverage; returns popcount 0..18
int  sentai_geom_land_cov(float cx, float cy, float max_r,
                          uint8_t* mask_out, int* verified_cells_out, float* miss_deg_out);
int  sentai_geom_hx_cov(uint32_t* mask_t1_out, uint32_t* mask_t2_out,
                        int* n_bins_out, float* miss_deg_out);

// =========================================================================
// Dedicated C++ FreeRTOS Background Worker (GeomTask, sentai_geom_task.cc)
// Mirrors CameraTask / PrepTask / InferTask / SlamTask / SafetyTask pattern:
// Python starts/stops the task and inspects state; all continuous 3D voxel
// mapping and Helix capture/solve run deterministically in C++.
// =========================================================================
typedef enum {
    GEOM_MODE_IDLE        = 0,
    GEOM_MODE_LIVE        = 1,  // Continuous dual-cam (cam0 + cam1) 3D voxel mapping @ 20 Hz
    GEOM_MODE_HELIX_CAP   = 2,  // Autonomous C++ yaw-matched Helix frame capture @ 20 Hz
    GEOM_MODE_HELIX_SOLVE = 3,  // Background C++ Helix 3D voxel solve (~200 ms total)
} sentai_geom_mode_t;

typedef struct {
    int32_t running;
    int32_t mode;
    int32_t last_ms;
    int32_t nav_vox;
    int32_t nav_cols;
    int32_t land_haz;
    int32_t land_flat;
    int32_t hx_n1;
    int32_t hx_n2;
    int32_t hx_done;
    int32_t hx_new_vox;
    int32_t hx_solve_ms;
    uint32_t pairs_c0;
    uint32_t pairs_c1;
    float vis_agl;
    float z_surf;
} sentai_geom_status_t;

int  sentai_geom_task_start(int cam_mask);
int  sentai_geom_task_stop(void);
int  sentai_geom_task_running(void);
int  sentai_geom_task_set_mode(int mode, int cam_mask);
int  sentai_geom_task_hx_start(int n_turns, int dur_ms, int max_t1);
int  sentai_geom_task_hx_solve_bg(void);
void sentai_geom_task_status(sentai_geom_status_t* out);

// Mutex lock/unlock protecting shared voxel tables between GeomTask and MP bindings
int  sentai_geom_lock(uint32_t timeout_ms);
void sentai_geom_unlock(void);

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_GEOM_H_
