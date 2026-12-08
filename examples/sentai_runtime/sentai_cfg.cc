// sentai_cfg.cc -- Unified runtime configuration & 6-DOF camera extrinsics (/sys/sentai.ini).
// Placed in .sdram_text so it adds 0 B to ITCM/OCRAM.  Uses a single static 2 KiB SDRAM
// scratch buffer (zero heap allocation).

#include "sentai_cfg.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

#if !defined(SENTAI_PLATFORM_SIM)
#include "libs/base/fx_user_fs.h"
#endif
#include "sentai_link.h"

#if defined(__arm__)
#define CFG_COLD __attribute__((section(".sdram_text"), noinline))
#define CFG_SDRAM_BSS __attribute__((section(".sdram_bss")))
#else
#define CFG_COLD
#define CFG_SDRAM_BSS
#endif

namespace {

constexpr char kSentaiIniPath[] = "/sys/sentai.ini";
constexpr char kReliefIniPath[] = "/sys/relief.ini";  // legacy fallback
constexpr char kDefaultModel[]  = "/models/c2f_thick_yuv420_int8_edgetpu.tflite";

CFG_COLD void set_defaults(int is_hil, sentai_cfg_t* c) {
    c->active_profile        = is_hil ? 1 : 0;
    c->cam_fps               = 45;
    c->cam_vts               = 0;
    c->cam_yuv               = 1;
    c->cam_ratio_a           = 1;
    c->cam_ratio_b           = 1;
    c->cam_hflip             = -1;
    c->cam_vflip             = -1;
    strncpy(c->tpu_model, kDefaultModel, sizeof(c->tpu_model) - 1u);
    c->tpu_model[sizeof(c->tpu_model) - 1u] = '\0';

    c->relief_adaptive       = 1;
    c->relief_step_min       = 0.005f;
    c->relief_max_omega_dps  = 25.0f;
    c->relief_min_gap_ms     = 120u;
    c->relief_dense          = 1;

    c->takeoff_alt_m         = 5.0f;
    c->cruise_speed_mps      = 2.0f;
    c->ped_excl_m            = 2.0f;

    if (is_hil) {
        // Optical HIL rig: AirSim settings.json camera offsets + display lag + rig self-calibration.
        c->pose_lag_ms      = 250u;
        c->cam0_u_off       = 8.37f;
        c->cam0_v_off       = -1.54f;
        c->cam[0]           = {0.00f, 0.00f, 0.10f, 0.00f, -90.00f, -7.20f};
        c->cam[1]           = {0.30f, 0.00f, 0.00f, 2.92f, -40.20f, -7.16f};
    } else {
        // Real hardware airframe: ~1 frame CSI lag, 6 cm forward camera baseline relative to nadir.
        c->pose_lag_ms      = 25u;
        c->cam0_u_off       = 0.0f;
        c->cam0_v_off       = 0.0f;
        c->cam[0]           = {0.00f, 0.00f, 0.00f, 0.00f, -90.00f, 0.00f};
        c->cam[1]           = {0.06f, 0.00f, 0.00f, 0.00f, -45.00f, 0.00f};
    }
}

CFG_COLD char* trim_ws(char* s) {
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
    size_t len = strlen(s);
    while (len > 0u && (s[len - 1u] == ' ' || s[len - 1u] == '\t' || s[len - 1u] == '\r' || s[len - 1u] == '\n')) {
        s[--len] = '\0';
    }
    return s;
}

CFG_COLD bool parse_float_clamped(const char* val, float lo, float hi, float* dst) {
    char* end = nullptr;
    float v = strtof(val, &end);
    if (end == val || !isfinite(v) || v < lo || v > hi) return false;
    *dst = v;
    return true;
}

CFG_COLD void apply_kv(const char* key, const char* val, int pass, sentai_cfg_t* c) {
    if (pass == 0) {
        if (strcmp(key, "mode") == 0) {
            if (strcmp(val, "hil") == 0 || strcmp(val, "1") == 0) c->mode = 1;
            else if (strcmp(val, "real") == 0 || strcmp(val, "2") == 0) c->mode = 2;
            else c->mode = 0;
        }
        return;
    }

    // Camera & TPU
    if (strcmp(key, "cam_fps") == 0) {
        int v = atoi(val);
        if (v == 15 || v == 22 || v == 30 || v == 45 || v == 60 || v == 90) c->cam_fps = v;
    } else if (strcmp(key, "cam_vts") == 0) {
        int v = atoi(val);
        if (v == 0 || (v >= 520 && v <= 4095)) c->cam_vts = v;
    } else if (strcmp(key, "cam_yuv") == 0) {
        c->cam_yuv = (atoi(val) != 0) ? 1 : 0;
    } else if (strcmp(key, "cam_ratio_a") == 0) {
        int v = atoi(val);
        if (v >= 0 && v <= 100) c->cam_ratio_a = v;
    } else if (strcmp(key, "cam_ratio_b") == 0) {
        int v = atoi(val);
        if (v >= 0 && v <= 100) c->cam_ratio_b = v;
    } else if (strcmp(key, "cam_hflip") == 0) {
        int v = atoi(val);
        if (v >= -1 && v <= 1) c->cam_hflip = v;
    } else if (strcmp(key, "cam_vflip") == 0) {
        int v = atoi(val);
        if (v >= -1 && v <= 1) c->cam_vflip = v;
    } else if (strcmp(key, "tpu_model") == 0) {
        if (val[0] == '/' && strlen(val) < sizeof(c->tpu_model)) {
            strncpy(c->tpu_model, val, sizeof(c->tpu_model) - 1u);
            c->tpu_model[sizeof(c->tpu_model) - 1u] = '\0';
        }
    }
    // Relief cadence & optical offsets (supports both short relief.ini names and relief_* names)
    else if (strcmp(key, "adaptive") == 0 || strcmp(key, "relief_adaptive") == 0) {
        c->relief_adaptive = (atoi(val) != 0) ? 1 : 0;
    } else if (strcmp(key, "pose_lag_ms") == 0) {
        long v = strtol(val, nullptr, 10);
        if (v >= 0 && v <= 1000) c->pose_lag_ms = static_cast<uint32_t>(v);
    } else if (strcmp(key, "min_gap_ms") == 0 || strcmp(key, "relief_min_gap_ms") == 0) {
        long v = strtol(val, nullptr, 10);
        if (v >= 0 && v <= 2000) c->relief_min_gap_ms = static_cast<uint32_t>(v);
    } else if (strcmp(key, "step_min") == 0 || strcmp(key, "relief_step_min") == 0) {
        (void)parse_float_clamped(val, 0.0f, 0.10f, &c->relief_step_min);
    } else if (strcmp(key, "max_omega_dps") == 0 || strcmp(key, "relief_max_omega_dps") == 0) {
        (void)parse_float_clamped(val, 0.0f, 360.0f, &c->relief_max_omega_dps);
    } else if (strcmp(key, "relief_dense") == 0) {
        c->relief_dense = (atoi(val) != 0) ? 1 : 0;
    } else if (strcmp(key, "u_off") == 0 || strcmp(key, "cam0_u_off") == 0) {
        (void)parse_float_clamped(val, -80.0f, 80.0f, &c->cam0_u_off);
    } else if (strcmp(key, "v_off") == 0 || strcmp(key, "cam0_v_off") == 0) {
        (void)parse_float_clamped(val, -80.0f, 80.0f, &c->cam0_v_off);
    }
    // 6-DOF camera 0 (nadir) extrinsics relative to drone center (Body FRD)
    else if (strcmp(key, "cam0_x") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[0].x);
    else if (strcmp(key, "cam0_y") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[0].y);
    else if (strcmp(key, "cam0_z") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[0].z);
    else if (strcmp(key, "cam0_roll_deg") == 0)  (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[0].roll_deg);
    else if (strcmp(key, "cam0_pitch_deg") == 0) (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[0].pitch_deg);
    else if (strcmp(key, "cam0_yaw_deg") == 0 || strcmp(key, "yaw_off_deg") == 0)
                                                 (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[0].yaw_deg);
    // 6-DOF camera 1 (forward) extrinsics relative to drone center (Body FRD)
    else if (strcmp(key, "cam1_x") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[1].x);
    else if (strcmp(key, "cam1_y") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[1].y);
    else if (strcmp(key, "cam1_z") == 0)         (void)parse_float_clamped(val, -2.0f, 2.0f, &c->cam[1].z);
    else if (strcmp(key, "cam1_roll_deg") == 0)  (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[1].roll_deg);
    else if (strcmp(key, "cam1_pitch_deg") == 0) (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[1].pitch_deg);
    else if (strcmp(key, "cam1_yaw_deg") == 0)   (void)parse_float_clamped(val, -180.0f, 180.0f, &c->cam[1].yaw_deg);
    // Mission / safety
    else if (strcmp(key, "takeoff_alt_m") == 0)    (void)parse_float_clamped(val, 1.5f, 30.0f, &c->takeoff_alt_m);
    else if (strcmp(key, "cruise_speed_mps") == 0) (void)parse_float_clamped(val, 0.3f, 10.0f, &c->cruise_speed_mps);
    else if (strcmp(key, "ped_excl_m") == 0)       (void)parse_float_clamped(val, 0.5f, 10.0f, &c->ped_excl_m);
}

CFG_COLD void parse_ini(const char* buf, size_t len, int pass, int want_hil, sentai_cfg_t* c) {
    int sec = 0;  // 0 = top/[common], 1 = [hil], 2 = [real], 3 = other
    char line[160];
    size_t pos = 0;
    while (pos < len) {
        size_t n = 0;
        while (pos < len && buf[pos] != '\n') {
            if (n + 1u < sizeof(line)) line[n++] = buf[pos];
            ++pos;
        }
        if (pos < len && buf[pos] == '\n') ++pos;
        line[n] = '\0';
        for (size_t i = 0; i < n; ++i) {
            if (line[i] == '#' || line[i] == ';') { line[i] = '\0'; break; }
        }
        char* s = trim_ws(line);
        if (s[0] == '\0') continue;
        if (s[0] == '[') {
            char* rb = strchr(s, ']');
            if (rb) *rb = '\0';
            char* sn = trim_ws(s + 1);
            if (strcmp(sn, "common") == 0) sec = 0;
            else if (strcmp(sn, "hil") == 0) sec = 1;
            else if (strcmp(sn, "real") == 0) sec = 2;
            else sec = 3;
            continue;
        }
        if (pass == 0 && sec != 0) continue;
        if (pass == 1 && !(sec == 0 || (want_hil && sec == 1) || (!want_hil && sec == 2))) continue;
        char* eq = strchr(s, '=');
        if (!eq) continue;
        *eq = '\0';
        char* k = trim_ws(s);
        char* v = trim_ws(eq + 1);
        if (k[0] != '\0' && v[0] != '\0') apply_kv(k, v, pass, c);
    }
}

}  // namespace

extern "C" {

CFG_COLD void sentai_cfg_load(sentai_cfg_t* out, int mode_override) {
    if (!out) return;
    static char s_ini_buf[2048] CFG_SDRAM_BSS;
    memset(out, 0, sizeof(*out));
    out->mode = (mode_override >= 0 && mode_override <= 2) ? mode_override : 0;

    size_t ini_len = 0;
    int ini_src = 0;
#if !defined(SENTAI_PLATFORM_SIM)
    if (FxUserIsMounted()) {
        if (FxUserFileExists(kSentaiIniPath)) {
            ini_len = FxUserReadFile(kSentaiIniPath, reinterpret_cast<uint8_t*>(s_ini_buf), sizeof(s_ini_buf) - 1u);
            ini_src = (ini_len > 0u) ? 1 : 0;
        } else if (FxUserFileExists(kReliefIniPath)) {
            ini_len = FxUserReadFile(kReliefIniPath, reinterpret_cast<uint8_t*>(s_ini_buf), sizeof(s_ini_buf) - 1u);
            ini_src = (ini_len > 0u) ? 2 : 0;
        }
        s_ini_buf[ini_len] = '\0';
    }
#endif
    out->ini_loaded = ini_src;
    if (ini_len > 0u && mode_override < 0) {
        parse_ini(s_ini_buf, ini_len, 0, 0, out);
    }

    int is_hil = 0;
    if (out->mode == 1) is_hil = 1;
    else if (out->mode == 2) is_hil = 0;
    else is_hil = (sentai_link_is_hil() == 1) ? 1 : 0;

    set_defaults(is_hil, out);
    if (ini_len > 0u) {
        parse_ini(s_ini_buf, ini_len, 1, is_hil, out);
    }
}

void sentai_cfg_cam_world_pos(const sentai_cam_extr_t* extr,
                              float drone_n, float drone_e, float drone_alt,
                              float roll_rad, float pitch_rad, float yaw_rad,
                              float* cam_n, float* cam_e, float* cam_alt) {
    if (!extr || (extr->x == 0.0f && extr->y == 0.0f && extr->z == 0.0f)) {
        if (cam_n)   *cam_n   = drone_n;
        if (cam_e)   *cam_e   = drone_e;
        if (cam_alt) *cam_alt = drone_alt;
        return;
    }
    const float cr = cosf(roll_rad),  sr = sinf(roll_rad);
    const float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
    const float cy = cosf(yaw_rad),   sy = sinf(yaw_rad);
    const float x = extr->x, y = extr->y, z = extr->z;
    // R_body2ned = Rz(yaw) * Ry(pitch) * Rx(roll) applied to Body FRD (x, y, z)
    const float dn = (cy * cp) * x
                   + (cy * sp * sr - sy * cr) * y
                   + (cy * sp * cr + sy * sr) * z;
    const float de = (sy * cp) * x
                   + (sy * sp * sr + cy * cr) * y
                   + (sy * sp * cr - cy * sr) * z;
    const float dd = (-sp) * x
                   + (cp * sr) * y
                   + (cp * cr) * z;
    if (cam_n)   *cam_n   = drone_n + dn;
    if (cam_e)   *cam_e   = drone_e + de;
    if (cam_alt) *cam_alt = drone_alt - dd;  // alt is up (-Z_ned)
}

}  // extern "C"
