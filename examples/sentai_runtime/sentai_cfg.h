// sentai_cfg.h -- Unified runtime configuration & 6-DOF camera extrinsics (/sys/sentai.ini).
//
// Auto-selects [hil] vs [real] profile from PX4 MAVLink HEARTBEAT (MAV_MODE_FLAG_HIL_ENABLED),
// with optional overrides from /sys/sentai.ini (fallback /sys/relief.ini) on microSD.
// All fields are range-clamped with safe compiled-in defaults; missing or malformed files
// never prevent boot or flight.
#ifndef SENTAI_CFG_H_
#define SENTAI_CFG_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 6-DOF camera mounting relative to drone center (PX4 Body FRD frame):
//   Position (m): +x forward, +y right, +z down.
//   Orientation (deg): roll about +x, pitch about +y (negative = tilted down; -90 = nadir),
//                      yaw about +z (+ = nose right).
typedef struct {
    float x, y, z;
    float roll_deg, pitch_deg, yaw_deg;
} sentai_cam_extr_t;

typedef struct {
    // Profile resolution
    int      mode;                  // 0=auto (PX4 HB HIL bit), 1=force HIL, 2=force REAL
    int      active_profile;        // 1=HIL, 0=REAL
    int      ini_loaded;            // 0=none, 1=/sys/sentai.ini, 2=/sys/relief.ini

    // Camera & EdgeTPU settings
    int      cam_fps;               // 15 / 30 / 45 / 60
    int      cam_vts;               // 0 = sensor default (984 @ 45fps); >480 overrides 0x380E/0F
    int      cam_yuv;               // 1 = YUV420, 0 = RGB
    int      cam_ratio_a;           // dual-cam alternation ratio A (default 1)
    int      cam_ratio_b;           // dual-cam alternation ratio B (default 1)
    int      cam_hflip;             // -1 = driver default, 0/1 override
    int      cam_vflip;             // -1 = driver default, 0/1 override
    char     tpu_model[96];         // path to .tflite model on SD

    // 6-DOF extrinsics for cam0 (nadir) and cam1 (forward) relative to drone center (Body FRD)
    sentai_cam_extr_t cam[2];

    // Optical-centre calibration (cam0, 320x240 px) & relief cadence
    uint32_t pose_lag_ms;           // image-to-pose lag (ms): HIL=250, REAL=25
    float    cam0_u_off;            // HIL=8.37, REAL=0.0
    float    cam0_v_off;            // HIL=-1.54, REAL=0.0
    int      relief_adaptive;       // 1=adaptive spatial+angular+min_gap, 0=fixed div
    float    relief_step_min;       // spatial gate fraction of alt (default 0.005)
    float    relief_max_omega_dps;  // angular-rate reject threshold deg/s (default 25.0)
    uint32_t relief_min_gap_ms;     // min ms between accepted frames per cam (default 120)
    int      relief_dense;          // 1=dense obstacle evidence enabled, 0=off

    // Mission / safety tuning (non-brickable operational defaults)
    float    takeoff_alt_m;         // default 5.0
    float    cruise_speed_mps;      // default 2.0
    float    ped_excl_m;            // dynamic pedestrian exclusion radius (m, default 2.0)
} sentai_cfg_t;

// Resolve defaults (from PX4 HIL auto-detect or forced mode) + optional /sys/sentai.ini into *out.
// mode_override: -1 = use ini/auto, 0 = auto, 1 = force HIL, 2 = force REAL.
void sentai_cfg_load(sentai_cfg_t* out, int mode_override);

// Transform drone center NED position + attitude (rad) to camera optical center (n_cam, e_cam, alt_cam)
// using Body-FRD lever-arm (extr->x, extr->y, extr->z).
void sentai_cfg_cam_world_pos(const sentai_cam_extr_t* extr,
                              float drone_n, float drone_e, float drone_alt,
                              float roll_rad, float pitch_rad, float yaw_rad,
                              float* cam_n, float* cam_e, float* cam_alt);

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_CFG_H_
