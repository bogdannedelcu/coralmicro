// modsentai_flow.c -- MicroPython bindings for sentai.flow.
//
// Single architecture (build #1130+): everything on M7, in C++,
// in flow_task.cc.  M4 is no longer used (see flow_task.cc header
// for the rationale).  Bindings dropped the "m4_" prefix to reflect
// the new home.  Old `m4_*` names kept as aliases for one release.

#include <string.h>

#include "flow_shared.h"

extern int      sentai_flow_enable(void);
extern int      sentai_flow_start(int cam_id);
extern int      sentai_flow_stop(void);
extern uint32_t sentai_flow_detail_score(void);
extern int      sentai_flow_gray_stretch_set(int enable);
extern int      sentai_flow_gray_stretch_get(uint8_t* vmin, uint8_t* vmax);
extern void     sentai_flow_pub_stats(uint32_t* frames_published,
                                       uint32_t* grab_fail_total,
                                       uint32_t* grab_fail_streak,
                                       int* running);
extern void     sentai_flow_perf_cyc(uint32_t* pxp, uint32_t* rgb2y,
                                      uint32_t* stretch, uint32_t* sad,
                                      uint32_t* total, uint32_t* grab,
                                      uint32_t* loop);
extern void     sentai_flow_deadband_state(uint32_t* period_ms_x10,
                                            uint32_t* deadband_mgp,
                                            uint32_t* velocity_mgp_per_s);
#if defined(SENTAI_PLATFORM_SIM)
extern void     sentai_flow_poll_once(void);
#endif
extern void     sentai_flow_set_use_prep_slot(int on);
extern int      sentai_flow_get_use_prep_slot(void);
extern void     sentai_flow_set_slot_div(int n);
extern int      sentai_flow_get_slot_div(void);
extern int      sentai_fs_cache_write(const uint8_t* data, int size);
extern void     sentai_markers_get_cam_extrinsics_matrix(float t_body[3],
                                                         float R[9],
                                                         int* is_set);

// sentai.flow.enable() -> int (0 on success, -1 if no compute backend)
static mp_obj_t mod_sentai_flow_enable(void) {
    return mp_obj_new_int(sentai_flow_enable());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_enable_obj,
                                  mod_sentai_flow_enable);

// sentai.flow.start([cam_id=0]) -> int
//
// Default cam_id=0 (FRONT camera per cam_mux.h convention: I2C bus 1,
// MUX low).  Override at init by passing cam_id=1 (back camera).  The
// camera selection is captured ONCE at start; switching cameras
// mid-run requires stop+start (or sentai.camera.select() with the
// 1.5 s settle the visual snapshot path uses).
static mp_obj_t mod_sentai_flow_start(size_t n_args, const mp_obj_t *args) {
    int cam_id = 0;  // FRONT (cam0) by default
    if (n_args >= 1) cam_id = mp_obj_get_int(args[0]);
    int rc = sentai_flow_start(cam_id);
    if (rc != 0) {
        mp_raise_msg_varg(&mp_type_RuntimeError,
                          MP_ERROR_TEXT("flow.start failed (%d)"), rc);
    }
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_start_obj,
                                            0, 1, mod_sentai_flow_start);

// sentai.flow.stop() -> int
static mp_obj_t mod_sentai_flow_stop(void) {
    return mp_obj_new_int(sentai_flow_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_stop_obj,
                                  mod_sentai_flow_stop);

// sentai.flow.use_prep_slot([on]) -> int (current state)
// Selects the FlowTask frame source. 0 = standalone cam_grab (ISR-paced,
// default on HW; works with no pipeline). 1 = consume PrepTask's shared
// FLOW_GRAY_80x60 slot -> one camera read feeds detection + flow + markers
// (requires the detection pipeline / PrepTask running). Call BEFORE flow.start().
static mp_obj_t mod_sentai_flow_use_prep_slot(size_t n_args, const mp_obj_t *args) {
    if (n_args >= 1) sentai_flow_set_use_prep_slot(mp_obj_is_true(args[0]) ? 1 : 0);
    return mp_obj_new_int(sentai_flow_get_use_prep_slot());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_use_prep_slot_obj,
                                            0, 1, mod_sentai_flow_use_prep_slot);

// sentai.flow.slot_div([n]) -> int (current divisor)
// PrepTask produces the shared FLOW_GRAY_80x60 slot every n-th camera frame.
// Higher n = flow processes less often -> less M7/SEMC load under concurrent
// detection. Call BEFORE flow.start(). Default 2.
static mp_obj_t mod_sentai_flow_slot_div(size_t n_args, const mp_obj_t *args) {
    if (n_args >= 1) sentai_flow_set_slot_div(mp_obj_get_int(args[0]));
    return mp_obj_new_int(sentai_flow_get_slot_div());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_slot_div_obj,
                                            0, 1, mod_sentai_flow_slot_div);

// ---- s240: M4 flow offload ----
extern int  sentai_flow_m4_boot(uint32_t timeout_ms);
extern int  sentai_flow_m4_stop_worker(void);
extern int  sentai_flow_m4_read(int* dx, int* dy, int* conf, uint32_t* seq,
                                uint32_t* cyc, uint32_t* hb, uint32_t* state,
                                uint32_t* frames);
extern void sentai_flow_m4_set_mode(int on);
extern int  sentai_flow_m4_get_mode(void);

// sentai.flow.m4_start([timeout_ms]) -> int rc (0 ok, -1 no M4 ELF, -2 M4
// didn't come up).  Enables M4-offload mode (M7 publishes gray, M4 computes
// SAD off both M7 buses) then boots the M4 + sends START.  Call AFTER
// flow.use_prep_slot(1) + flow.start() so the gray is flowing.
static mp_obj_t mod_sentai_flow_m4_start(size_t n_args, const mp_obj_t *args) {
    uint32_t to = (n_args >= 1) ? (uint32_t)mp_obj_get_int(args[0]) : 1000u;
    sentai_flow_m4_set_mode(1);
    int rc = sentai_flow_m4_boot(to);
    if (rc != 0) sentai_flow_m4_set_mode(0);   // roll back on failure
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_m4_start_obj,
                                            0, 1, mod_sentai_flow_m4_start);

// sentai.flow.m4_stop() -> int rc.  Sends STOP to the M4 and returns M7 flow
// to local compute (the M4 core stays booted; it just idles).
static mp_obj_t mod_sentai_flow_m4_stop(void) {
    sentai_flow_m4_set_mode(0);
    return mp_obj_new_int(sentai_flow_m4_stop_worker());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_m4_stop_obj,
                                 mod_sentai_flow_m4_stop);

// sentai.flow.m4_result() -> tuple (rc, dx, dy, conf, frame_seq, cycles,
// heartbeat, m4_state, frames_processed).  rc<0 => M4 not up.
static mp_obj_t mod_sentai_flow_m4_result(void) {
    int dx = 0, dy = 0, conf = 0;
    uint32_t seq = 0, cyc = 0, hb = 0, st = 0, fr = 0;
    int rc = sentai_flow_m4_read(&dx, &dy, &conf, &seq, &cyc, &hb, &st, &fr);
    mp_obj_t t[9] = {
        mp_obj_new_int(rc),  mp_obj_new_int(dx),  mp_obj_new_int(dy),
        mp_obj_new_int(conf), mp_obj_new_int_from_uint(seq),
        mp_obj_new_int_from_uint(cyc), mp_obj_new_int_from_uint(hb),
        mp_obj_new_int_from_uint(st),  mp_obj_new_int_from_uint(fr),
    };
    return mp_obj_new_tuple(9, t);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_m4_result_obj,
                                 mod_sentai_flow_m4_result);

// sentai.flow.read() -> dict
//
// Returns the latest SAD result.  All fields published by the M7
// publisher path; same shape across builds for driver compat.
static mp_obj_t mod_sentai_flow_read(void) {
    volatile flow_shared_t* sh = &FLOW_SHARED();
    int alive = (sh->magic == FLOW_SHARED_MAGIC);
    int cam_id = sh->frame_cam_id;
    if (cam_id == 255) cam_id = -1;
    mp_obj_t d = mp_obj_new_dict(8);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_alive), mp_obj_new_bool(alive));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_state),
                      mp_obj_new_int_from_uint(sh->m4_state));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_dx),
                      mp_obj_new_int(sh->last_dx));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_dy),
                      mp_obj_new_int(sh->last_dy));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_sad),
                      mp_obj_new_int_from_uint(sh->last_sad));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_confidence),
                      mp_obj_new_int(sh->last_confidence));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_frame_seq),
                      mp_obj_new_int_from_uint(sh->last_frame_seq));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_cam_id),
                      mp_obj_new_int(cam_id));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_read_obj,
                                  mod_sentai_flow_read);

// sentai.flow.read_tuple() -> (alive, state, dx, dy, confidence, frame_seq, cam_id)
static mp_obj_t mod_sentai_flow_read_tuple(void) {
    volatile flow_shared_t* sh = &FLOW_SHARED();
    int cam_id = sh->frame_cam_id;
    if (cam_id == 255) cam_id = -1;
    mp_obj_t items[7] = {
        mp_obj_new_bool(sh->magic == FLOW_SHARED_MAGIC),
        mp_obj_new_int_from_uint(sh->m4_state),
        mp_obj_new_int(sh->last_dx),
        mp_obj_new_int(sh->last_dy),
        mp_obj_new_int(sh->last_confidence),
        mp_obj_new_int_from_uint(sh->last_frame_seq),
        mp_obj_new_int(cam_id),
    };
    return mp_obj_new_tuple(7, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_read_tuple_obj,
                                  mod_sentai_flow_read_tuple);

// sentai.flow.body_read() -> dict with body-frame conversion.
//
// Uses the same body<-camera-optical extrinsics configured in sentai.markers
// so flow and marker/PnP code share one camera convention.  For small optical
// flow displacements the image-plane vector is mapped with the first two
// columns of R_B_C:
//   body_fw   = R[0] * dx + R[1] * dy
//   body_left = R[3] * dx + R[4] * dy
// If sentai.markers has not configured extrinsics yet, keep the legacy
// cam_id fallback for diagnostics/backward compatibility.
static mp_obj_t mod_sentai_flow_body_read(void) {
    volatile flow_shared_t* sh = &FLOW_SHARED();
    int alive = (sh->magic == FLOW_SHARED_MAGIC);
    int32_t dx = sh->last_dx;
    int32_t dy = sh->last_dy;
    int cam_id = sh->frame_cam_id;
    if (cam_id == 255) cam_id = -1;
    int32_t body_fw, body_left;
    float t_body[3];
    float R[9];
    int extrinsics_set = 0;
    sentai_markers_get_cam_extrinsics_matrix(t_body, R, &extrinsics_set);
    (void)t_body;
    if (extrinsics_set) {
        const float fw = R[0] * (float)dx + R[1] * (float)dy;
        const float lf = R[3] * (float)dx + R[4] * (float)dy;
        body_fw = (int32_t)(fw >= 0.0f ? fw + 0.5f : fw - 0.5f);
        body_left = (int32_t)(lf >= 0.0f ? lf + 0.5f : lf - 0.5f);
    } else if (cam_id == 0) {
        body_fw = -dx; body_left = +dy;
    } else {
        body_fw = +dx; body_left = -dy;
    }
    mp_obj_t d = mp_obj_new_dict(7);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_alive), mp_obj_new_bool(alive));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_body_fw),   mp_obj_new_int(body_fw));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_body_left), mp_obj_new_int(body_left));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_dx), mp_obj_new_int(dx));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_dy), mp_obj_new_int(dy));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_frame_seq),
                      mp_obj_new_int_from_uint(sh->last_frame_seq));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_cam_id),
                      mp_obj_new_int(cam_id));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_body_read_obj,
                                  mod_sentai_flow_body_read);

// sentai.flow.gray_snap([cam_id[, with_seq]]) -> bytes | (bytes, seq) | None
//   0 args: legacy copy of sh->gray (80x60 published gray)
//   1 arg (cam_id = 0 or 1): tear-free per-camera 80x60 pure-Y snapshot from PrepTask
//   2 args (cam_id, True): returns (bytes, seq) monotonic counter for that camera
extern int sentai_prep_copy_cam_gray(int cam_id, uint8_t* dst, uint32_t* out_seq);
extern int sentai_prep_copy_cam_gray_hi(int cam_id, uint8_t* dst, uint32_t* out_seq);
extern void sentai_prep_gray_hi_enable(int on);
extern int sentai_hirec_start(const char* dir, int div) __attribute__((weak));
extern int sentai_hirec_stop(void) __attribute__((weak));
extern void sentai_hirec_stats(uint32_t* out7) __attribute__((weak));
extern int sentai_relief_task_start(int div) __attribute__((weak));
extern int sentai_relief_task_stop(void) __attribute__((weak));
extern void sentai_relief_task_stats(uint32_t* out20) __attribute__((weak));
extern int sentai_relief_task_origin_cm(int axis) __attribute__((weak));
extern void sentai_relief_task_stats_fwd(uint32_t* out10) __attribute__((weak));
extern int sentai_relief_task_info(int what) __attribute__((weak));
extern int sentai_relief_cell_safe(int gi, int gj) __attribute__((weak));
extern int sentai_relief_cell(int gi, int gj, int pct, int min_count, float* h_m) __attribute__((weak));
static mp_obj_t mod_sentai_flow_gray_snap(size_t n_args, const mp_obj_t* args) {
    // EXP-s287 debug capture: gray_snap(cam, 1, 2) prints the 320x240 snapshot as "H|cam|seq|320|240" plus
    // 240 lines of 640 hex characters and returns seq (None until a frame exists); gray_snap(cam, 1, 3)
    // switches the 320x240 producer off.  The first call switches it on.
    if (n_args >= 3) {
        const int cam_id = mp_obj_get_int(args[0]);
        const int mode = mp_obj_get_int(args[2]);
        static uint8_t s_tmp_hi[320 * 240] __attribute__((section(".sdram_bss")));
        static const char kHex[] = "0123456789abcdef";
        char line[642];
        uint32_t seq = 0;
        if (mode == 3) { sentai_prep_gray_hi_enable(0); return mp_const_none; }
        // EXP-s287 SD recorder (sentai_hirec.cc), driven through the same debug entry so that no new
        // names are needed: (div, 1, 4) start into /log/hr keeping every div-th frame per camera,
        // (0, 1, 5) stop and flush, (0, 1, 6) -> (active, records, drops, files, write_errors, mean_ms, max_ms).
        if (mode >= 4 && mode <= 6) {
            if (!sentai_hirec_start || !sentai_hirec_stop || !sentai_hirec_stats) return mp_const_none;
            if (mode == 4) {
                sentai_prep_gray_hi_enable(1);
                return mp_obj_new_int(sentai_hirec_start("/log/hr", cam_id));
            }
            if (mode == 5) {
                const int rc = sentai_hirec_stop();
                sentai_prep_gray_hi_enable(0);
                return mp_obj_new_int(rc);
            }
            uint32_t st[7] = {0, 0, 0, 0, 0, 0, 0};
            sentai_hirec_stats(st);
            mp_obj_t tup[7];
            for (int i = 0; i < 7; ++i) tup[i] = mp_obj_new_int_from_uint(st[i]);
            return mp_obj_new_tuple(7, tup);
        }
        // EXP-s289 height map (sentai_relief_task.cc), same debug entry: (d0 + 16 * d1, 1, 7) start with every
        // d0-th frame of camera 0 and every d1-th of the forward camera (d1 = 0: off), (1, 1, 9) -> 10 forward-camera counters, (0, 1, 8) stop, (0, 1, 9) -> 20 counters (see sentai_relief_task_stats),
        // (cell, 1, 10) with cell = north_index * 128 + east_index -> height in cm at the 90th percentile,
        // or None when the cell has fewer than 2 points.
        if (mode >= 7 && mode <= 10) {
            if (!sentai_relief_task_start || !sentai_relief_task_stop || !sentai_relief_task_stats || !sentai_relief_cell) return mp_const_none;
            if (mode == 7) {
                sentai_prep_gray_hi_enable(1);
                return mp_obj_new_int(sentai_relief_task_start(cam_id));
            }
            if (mode == 8) {
                const int rc = sentai_relief_task_stop();
                sentai_prep_gray_hi_enable(0);
                return mp_obj_new_int(rc);
            }
            if (mode == 9 && cam_id == 1 && sentai_relief_task_stats_fwd) {   // forward camera: 10 counters
                uint32_t sf[10];
                memset(sf, 0, sizeof(sf));
                sentai_relief_task_stats_fwd(sf);
                mp_obj_t tf[10];
                for (int i = 0; i < 10; ++i) tf[i] = mp_obj_new_int_from_uint(sf[i]);
                return mp_obj_new_tuple(10, tf);
            }
            if (mode == 9) {
                uint32_t st[20];
                memset(st, 0, sizeof(st));
                sentai_relief_task_stats(st);
                mp_obj_t tup[20];
                for (int i = 0; i < 20; ++i) tup[i] = mp_obj_new_int_from_uint(st[i]);
                return mp_obj_new_tuple(20, tup);
            }
            float h_m = 0.0f;
            // cell 16384 / 16385: world north / east of the grid corner, in cm (the task snaps it to the cell size)
            if ((cam_id == 16384 || cam_id == 16385) && sentai_relief_task_origin_cm) return mp_obj_new_int(sentai_relief_task_origin_cm(cam_id - 16384));
            // cell 16390 + k: read-out k of sentai_relief_task_info (0 heading correction, 1 heading error left,
            // both in 0.01 deg; 2 / 3 / 4 landing pad north cm / east cm / side cm, computed at 2)
            if (cam_id >= 16390 && cam_id < 16390 + 1000 + 16384 && sentai_relief_task_info) return mp_obj_new_int(sentai_relief_task_info(cam_id - 16390));
            // cell + 65536 * pct: another percentile (pct 1..100); pct 101: 1 when the cell is safe for landing
            const int pct = (cam_id >> 16) & 0xFF, cell = cam_id & 0xFFFF;
            if (pct == 101 && sentai_relief_cell_safe) return mp_obj_new_int(cell < 16384 ? sentai_relief_cell_safe(cell / 128, cell % 128) : 0);
            if (cam_id < 0 || cell >= 16384 || sentai_relief_cell(cell / 128, cell % 128, (pct >= 1 && pct <= 100) ? pct : 90, 2, &h_m) != 1) return mp_const_none;
            return mp_obj_new_int((int)(h_m * 100.0f + (h_m >= 0.0f ? 0.5f : -0.5f)));
        }
        sentai_prep_gray_hi_enable(1);
        if (sentai_prep_copy_cam_gray_hi(cam_id, s_tmp_hi, &seq) != 0) return mp_const_none;
        mp_printf(&mp_plat_print, "H|%d|%u|320|240\n", cam_id, (unsigned)seq);
        for (int y = 0; y < 240; ++y) {
            const uint8_t* row = &s_tmp_hi[y * 320];
            for (int x = 0; x < 320; ++x) {
                line[2 * x] = kHex[row[x] >> 4];
                line[2 * x + 1] = kHex[row[x] & 15u];
            }
            line[640] = '\n';
            mp_print_strn(&mp_plat_print, line, 641, 0, 0, 0);
        }
        return mp_obj_new_int_from_uint(seq);
    }
    if (n_args >= 1) {
        const int cam_id = mp_obj_get_int(args[0]);
        static uint8_t s_tmp_cam_gray[FLOW_GRAY_PIXELS];
        uint32_t seq = 0;
        if (sentai_prep_copy_cam_gray(cam_id, s_tmp_cam_gray, &seq) != 0) {
            return mp_const_none;
        }
        mp_obj_t b = mp_obj_new_bytes(s_tmp_cam_gray, FLOW_GRAY_PIXELS);
        if (n_args >= 2 && mp_obj_is_true(args[1])) {
            mp_obj_t tup[2] = { b, mp_obj_new_int_from_uint(seq) };
            return mp_obj_new_tuple(2, tup);
        }
        return b;
    }
    volatile flow_shared_t* sh = &FLOW_SHARED();
    return mp_obj_new_bytes((const uint8_t*)sh->gray, FLOW_GRAY_PIXELS);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_gray_snap_obj, 0, 3,
                                           mod_sentai_flow_gray_snap);

// sentai.flow.gray_to_cache() -> int  (zero-alloc: copy gray straight
// into the diag write-cache; lets bulk-capture loops stay snappy
// without 4800 B per-iter MP heap churn).
static mp_obj_t mod_sentai_flow_gray_to_cache(void) {
    volatile flow_shared_t* sh = &FLOW_SHARED();
    return mp_obj_new_int(sentai_fs_cache_write(
        (const uint8_t*)sh->gray, FLOW_GRAY_PIXELS));
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_gray_to_cache_obj,
                                  mod_sentai_flow_gray_to_cache);

// sentai.flow.detail_score() -> int (gradient energy x100)
static mp_obj_t mod_sentai_flow_detail_score(void) {
    return mp_obj_new_int_from_uint(sentai_flow_detail_score());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_detail_score_obj,
                                  mod_sentai_flow_detail_score);

// sentai.flow.gray_stretch([enable]) -> dict
static mp_obj_t mod_sentai_flow_gray_stretch(size_t n_args,
                                              const mp_obj_t *args) {
    uint8_t vmin = 0, vmax = 0;
    int prev;
    if (n_args == 0) {
        prev = sentai_flow_gray_stretch_get(&vmin, &vmax);
    } else {
        int want = mp_obj_is_true(args[0]) ? 1 : 0;
        prev = sentai_flow_gray_stretch_set(want);
        sentai_flow_gray_stretch_get(&vmin, &vmax);
    }
    mp_obj_t d = mp_obj_new_dict(3);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_enabled),
                      mp_obj_new_bool(prev != 0));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_last_vmin),
                      mp_obj_new_int(vmin));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_last_vmax),
                      mp_obj_new_int(vmax));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_flow_gray_stretch_obj,
                                            0, 1, mod_sentai_flow_gray_stretch);

// sentai.flow.period_ms() -> float
//
// Current per-frame sample period in milliseconds, derived from the
// rate-aware deadband state machine (sliding-window over the camera
// notify cadence). Useful for the drone-flow injection path that
// needs an explicit `dt` per measurement: pass this into the
// flow_pkt_t.dt field to match the actual integration window.
//
// Returns the *most recently observed* period; on cold start (before
// the first deadband recompute window completes) returns the
// 30-fps bootstrap value (33.3 ms).
static mp_obj_t mod_sentai_flow_period_ms(void) {
    uint32_t per_x10 = 333;
    sentai_flow_deadband_state(&per_x10, NULL, NULL);
    return mp_obj_new_float((float)per_x10 / 10.0f);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_period_ms_obj,
                                  mod_sentai_flow_period_ms);

// sentai.flow.pub_stats() -> dict (publisher diag counters)
static mp_obj_t mod_sentai_flow_pub_stats(void) {
    uint32_t frames = 0, grab_fail_total = 0, grab_fail_streak = 0;
    int running = 0;
    sentai_flow_pub_stats(&frames, &grab_fail_total,
                           &grab_fail_streak, &running);
    mp_obj_t d = mp_obj_new_dict(4);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_frames),
                      mp_obj_new_int_from_uint(frames));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_grab_fail_total),
                      mp_obj_new_int_from_uint(grab_fail_total));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_grab_fail_streak),
                      mp_obj_new_int_from_uint(grab_fail_streak));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_running),
                      mp_obj_new_bool(running));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_pub_stats_obj,
                                  mod_sentai_flow_pub_stats);

// sentai.flow.perf() -> dict (DWT cycle counts per stage; 800 cyc = 1us)
static mp_obj_t mod_sentai_flow_perf(void) {
    uint32_t pxp = 0, rgb2y = 0, stretch = 0, sad = 0,
             total = 0, grab = 0, loop = 0;
    sentai_flow_perf_cyc(&pxp, &rgb2y, &stretch, &sad, &total, &grab, &loop);
    mp_obj_t d = mp_obj_new_dict(7);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_pxp_cyc),     mp_obj_new_int_from_uint(pxp));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_rgb2y_cyc),   mp_obj_new_int_from_uint(rgb2y));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_stretch_cyc), mp_obj_new_int_from_uint(stretch));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_sad_cyc),     mp_obj_new_int_from_uint(sad));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_total_cyc),   mp_obj_new_int_from_uint(total));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_grab_cyc),    mp_obj_new_int_from_uint(grab));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_loop_cyc),    mp_obj_new_int_from_uint(loop));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_flow_perf_obj,
                                  mod_sentai_flow_perf);

// OP-S10-W17-T4: standalone SAD inner-loop bench (M7 ablation half).
// Pairs with sentai.diag.m4_aruco_bench(0xF10F) on M4 — both cores
// read the SAME OCRAM scratch zone (.tpu_input borrow) so the
// comparison measures pure core architecture.
extern uint32_t sentai_flow_test_sad(int shift_px);
static mp_obj_t mod_sentai_flow_test_sad(mp_obj_t shift_obj) {
    const int shift = mp_obj_get_int(shift_obj);
    return mp_obj_new_int_from_uint(sentai_flow_test_sad(shift));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_flow_test_sad_obj,
                                  mod_sentai_flow_test_sad);

// OP-S10-W18-T1: search-mode toggle for the M7 Flow SAD path.
// Accepts either a string ("exhaustive"/"diamond") or an int (0/1).
// Returns the previous mode as int.  Default at boot is 0 (exhaustive).
extern void sentai_flow_set_search_mode(int mode);
extern int  sentai_flow_get_search_mode(void);
static mp_obj_t mod_sentai_flow_set_search_mode(mp_obj_t mode_obj) {
    const int prev = sentai_flow_get_search_mode();
    int mode = 0;
    if (mp_obj_is_str(mode_obj)) {
        const char* s = mp_obj_str_get_str(mode_obj);
        if (s && (s[0] == 'd' || s[0] == 'D')) mode = 1;
    } else {
        mode = (mp_obj_get_int(mode_obj) == 1) ? 1 : 0;
    }
    sentai_flow_set_search_mode(mode);
    return mp_obj_new_int(prev);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_flow_set_search_mode_obj,
                                  mod_sentai_flow_set_search_mode);

// ---- module table ----
static const mp_rom_map_elem_t sentai_flow_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),       MP_ROM_QSTR(MP_QSTR_flow) },
    { MP_ROM_QSTR(MP_QSTR_enable),         MP_ROM_PTR(&mod_sentai_flow_enable_obj) },
    { MP_ROM_QSTR(MP_QSTR_start),          MP_ROM_PTR(&mod_sentai_flow_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),           MP_ROM_PTR(&mod_sentai_flow_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_use_prep_slot),  MP_ROM_PTR(&mod_sentai_flow_use_prep_slot_obj) },
    { MP_ROM_QSTR(MP_QSTR_slot_div),       MP_ROM_PTR(&mod_sentai_flow_slot_div_obj) },
    { MP_ROM_QSTR(MP_QSTR_m4_start),       MP_ROM_PTR(&mod_sentai_flow_m4_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_m4_stop),        MP_ROM_PTR(&mod_sentai_flow_m4_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_m4_result),      MP_ROM_PTR(&mod_sentai_flow_m4_result_obj) },
    { MP_ROM_QSTR(MP_QSTR_read),           MP_ROM_PTR(&mod_sentai_flow_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_tuple),     MP_ROM_PTR(&mod_sentai_flow_read_tuple_obj) },
    { MP_ROM_QSTR(MP_QSTR_body_read),      MP_ROM_PTR(&mod_sentai_flow_body_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_gray_snap),      MP_ROM_PTR(&mod_sentai_flow_gray_snap_obj) },
    { MP_ROM_QSTR(MP_QSTR_gray_to_cache),  MP_ROM_PTR(&mod_sentai_flow_gray_to_cache_obj) },
    { MP_ROM_QSTR(MP_QSTR_detail_score),   MP_ROM_PTR(&mod_sentai_flow_detail_score_obj) },
    { MP_ROM_QSTR(MP_QSTR_gray_stretch),   MP_ROM_PTR(&mod_sentai_flow_gray_stretch_obj) },
    { MP_ROM_QSTR(MP_QSTR_period_ms),      MP_ROM_PTR(&mod_sentai_flow_period_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_pub_stats),      MP_ROM_PTR(&mod_sentai_flow_pub_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_perf),           MP_ROM_PTR(&mod_sentai_flow_perf_obj) },
    { MP_ROM_QSTR(MP_QSTR__test_sad),      MP_ROM_PTR(&mod_sentai_flow_test_sad_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_search_mode),
                                            MP_ROM_PTR(&mod_sentai_flow_set_search_mode_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_flow_globals, sentai_flow_globals_table);
static const mp_obj_module_t sentai_flow_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_flow_globals,
};
