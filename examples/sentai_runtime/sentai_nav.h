// sentai_nav.h -- Native C++ 20 Hz Deterministic Offboard Flight Controller (NavTask)
// Mirrors CameraTask / PrepTask / InferTask / GeomTask:
//   - Runs ForwardFlightGuard, carrot interpolation, Helix 3D spiral, multi-waypoint sweeps,
//     inline 20 Hz 3D voxel hazard braking, and C++ GCS link-loss watchdog in FreeRTOS.
//   - MicroPython issues declarative commands (goto / waypoints / helix / yaw / follow / hold)
//     and polls status().
#ifndef SENTAI_NAV_H_
#define SENTAI_NAV_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NAV_MODE_IDLE      = 0,
    NAV_MODE_GOTO      = 1,
    NAV_MODE_WAYPOINTS = 2,
    NAV_MODE_YAW       = 3,
    NAV_MODE_HELIX     = 4,
    NAV_MODE_FOLLOW    = 5,
} sentai_nav_mode_t;

typedef enum {
    NAV_STATE_IDLE     = 0,
    NAV_STATE_ACTIVE   = 1,
    NAV_STATE_DONE     = 2,
    NAV_STATE_HAZARD   = 3,  // Braked to AUTO.LOITER due to 3D voxel obstacle ahead
    NAV_STATE_WD_HOLD  = 4,  // Braked to AUTO.LOITER due to GCS link-loss watchdog
    NAV_STATE_TIMEOUT  = 5,
} sentai_nav_state_t;

typedef struct {
    int32_t running;
    int32_t state;
    int32_t mode;
    int32_t leg_idx;
    int32_t leg_tot;
    float   dist_xy;
    float   dist_z;
    int32_t fwd_pct;
    float   max_bk;
    int32_t haz_hit;
    float   haz_d;
    float   haz_z0;
    float   haz_z1;
    int32_t yaw_aligning;
    int32_t offb_active;
} sentai_nav_status_t;

int  sentai_nav_start(void);
int  sentai_nav_stop(void);
int  sentai_nav_running(void);

void sentai_nav_config(float spd, float v_dn, float fwd_deg, float rel_deg,
                       float micro_m, float micro_v, int obs_stop, float obs_look_m, float wd_s);

int  sentai_nav_goto(float tx, float ty, float tz, float spd, int obs_guard, uint32_t timeout_ms);
int  sentai_nav_waypoints(const float* xyz_triples, int count, float spd0, float spd_rest,
                          int obs_guard, uint32_t timeout_ms);
int  sentai_nav_yaw(float x, float y, float z, float target_yaw, uint32_t timeout_ms);
int  sentai_nav_helix(float hx, float hy, float alt1, float alt2, float dur_s,
                      int n_turns, float y0, uint32_t timeout_ms);
int  sentai_nav_follow_target(float tx, float ty, float tz, float spd, uint32_t timeout_ms);
int  sentai_nav_hold(void);
void sentai_nav_status(sentai_nav_status_t* out);

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_NAV_H_
