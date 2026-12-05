// modsentai_nav.c -- MicroPython declarative bindings for sentai.nav (20 Hz C++ NavTask, P0).

#include "sentai_nav.h"

static mp_obj_t mod_sentai_nav_start(void) {
    return mp_obj_new_int(sentai_nav_start());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_nav_start_obj, mod_sentai_nav_start);

static mp_obj_t mod_sentai_nav_stop(void) {
    return mp_obj_new_int(sentai_nav_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_nav_stop_obj, mod_sentai_nav_stop);

static mp_obj_t mod_sentai_nav_running(void) {
    return mp_obj_new_bool(sentai_nav_running() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_nav_running_obj, mod_sentai_nav_running);

// sentai.nav.config(spd, v_dn, fwd_deg, rel_deg, micro_m, micro_v, obs_stop, obs_look_m, wd_s)
static mp_obj_t mod_sentai_nav_config(size_t n_args, const mp_obj_t *args) {
    float spd  = (float)mp_obj_get_float(args[0]);
    float v_dn = (float)mp_obj_get_float(args[1]);
    float fdeg = (float)mp_obj_get_float(args[2]);
    float rdeg = (float)mp_obj_get_float(args[3]);
    float mm   = (float)mp_obj_get_float(args[4]);
    float mv   = (float)mp_obj_get_float(args[5]);
    int   ostp = mp_obj_get_int(args[6]);
    float look = (n_args >= 8) ? (float)mp_obj_get_float(args[7]) : 8.5f;
    float wds  = (n_args >= 9) ? (float)mp_obj_get_float(args[8]) : 0.0f;
    sentai_nav_config(spd, v_dn, fdeg, rdeg, mm, mv, ostp, look, wds);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_config_obj, 7, 9, mod_sentai_nav_config);

// sentai.nav.goto(tx, ty, tz[, spd=0, obs_guard=1, timeout_ms=60000]) -> rc
static mp_obj_t mod_sentai_nav_goto(size_t n_args, const mp_obj_t *args) {
    float tx = (float)mp_obj_get_float(args[0]);
    float ty = (float)mp_obj_get_float(args[1]);
    float tz = (float)mp_obj_get_float(args[2]);
    float spd = (n_args >= 4) ? (float)mp_obj_get_float(args[3]) : 0.0f;
    int og    = (n_args >= 5) ? mp_obj_get_int(args[4]) : 1;
    uint32_t to = (n_args >= 6) ? (uint32_t)mp_obj_get_int(args[5]) : 60000u;
    return mp_obj_new_int(sentai_nav_goto(tx, ty, tz, spd, og, to));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_goto_obj, 3, 6, mod_sentai_nav_goto);

// sentai.nav.waypoints(wps_list[, spd0=2.4, spd_rest=1.4, obs_guard=0, timeout_ms=90000]) -> rc
static mp_obj_t mod_sentai_nav_waypoints(size_t n_args, const mp_obj_t *args) {
    size_t len = 0;
    mp_obj_t *items = NULL;
    mp_obj_get_array(args[0], &len, &items);
    float buf[16 * 3];
    int n = 0;
    for (size_t i = 0; i < len && n < 16; ++i) {
        size_t tlen = 0;
        mp_obj_t *titems = NULL;
        mp_obj_get_array(items[i], &tlen, &titems);
        if (tlen >= 3) {
            buf[3 * n + 0] = (float)mp_obj_get_float(titems[0]);
            buf[3 * n + 1] = (float)mp_obj_get_float(titems[1]);
            buf[3 * n + 2] = (float)mp_obj_get_float(titems[2]);
            n++;
        }
    }
    float s0 = (n_args >= 2) ? (float)mp_obj_get_float(args[1]) : 2.4f;
    float sr = (n_args >= 3) ? (float)mp_obj_get_float(args[2]) : s0;
    int og   = (n_args >= 4) ? mp_obj_get_int(args[3]) : 0;
    uint32_t to = (n_args >= 5) ? (uint32_t)mp_obj_get_int(args[4]) : 90000u;
    return mp_obj_new_int(sentai_nav_waypoints(buf, n, s0, sr, og, to));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_waypoints_obj, 1, 5, mod_sentai_nav_waypoints);

// sentai.nav.yaw(x, y, z, target_yaw[, timeout_ms=20000]) -> rc
static mp_obj_t mod_sentai_nav_yaw(size_t n_args, const mp_obj_t *args) {
    float x = (float)mp_obj_get_float(args[0]);
    float y = (float)mp_obj_get_float(args[1]);
    float z = (float)mp_obj_get_float(args[2]);
    float ty = (float)mp_obj_get_float(args[3]);
    uint32_t to = (n_args >= 5) ? (uint32_t)mp_obj_get_int(args[4]) : 20000u;
    return mp_obj_new_int(sentai_nav_yaw(x, y, z, ty, to));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_yaw_obj, 4, 5, mod_sentai_nav_yaw);

// sentai.nav.helix(hx, hy, alt1, alt2, dur_s, n_turns, y0[, timeout_ms=90000]) -> rc
static mp_obj_t mod_sentai_nav_helix(size_t n_args, const mp_obj_t *args) {
    float hx = (float)mp_obj_get_float(args[0]);
    float hy = (float)mp_obj_get_float(args[1]);
    float a1 = (float)mp_obj_get_float(args[2]);
    float a2 = (float)mp_obj_get_float(args[3]);
    float ds = (float)mp_obj_get_float(args[4]);
    int nt   = mp_obj_get_int(args[5]);
    float y0 = (float)mp_obj_get_float(args[6]);
    uint32_t to = (n_args >= 8) ? (uint32_t)mp_obj_get_int(args[7]) : 90000u;
    return mp_obj_new_int(sentai_nav_helix(hx, hy, a1, a2, ds, nt, y0, to));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_helix_obj, 7, 8, mod_sentai_nav_helix);

// sentai.nav.follow(tx, ty, tz[, spd=1.8, timeout_ms=60000]) -> rc
static mp_obj_t mod_sentai_nav_follow(size_t n_args, const mp_obj_t *args) {
    float tx = (float)mp_obj_get_float(args[0]);
    float ty = (float)mp_obj_get_float(args[1]);
    float tz = (float)mp_obj_get_float(args[2]);
    float spd = (n_args >= 4) ? (float)mp_obj_get_float(args[3]) : 1.8f;
    uint32_t to = (n_args >= 5) ? (uint32_t)mp_obj_get_int(args[4]) : 60000u;
    return mp_obj_new_int(sentai_nav_follow_target(tx, ty, tz, spd, to));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_nav_follow_obj, 3, 5, mod_sentai_nav_follow);

static mp_obj_t mod_sentai_nav_hold(void) {
    return mp_obj_new_int(sentai_nav_hold());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_nav_hold_obj, mod_sentai_nav_hold);

// sentai.nav.status() -> (running, state, mode, leg_idx, leg_tot, dist_xy, dist_z,
//                         fwd_pct, max_bk, haz_hit, haz_d, haz_z0, haz_z1, yaw_align, offb_on)
static mp_obj_t mod_sentai_nav_status(void) {
    sentai_nav_status_t st;
    sentai_nav_status(&st);
    mp_obj_t tup[15] = {
        mp_obj_new_int(st.running), mp_obj_new_int(st.state), mp_obj_new_int(st.mode),
        mp_obj_new_int(st.leg_idx), mp_obj_new_int(st.leg_tot),
        mp_obj_new_float(st.dist_xy), mp_obj_new_float(st.dist_z),
        mp_obj_new_int(st.fwd_pct), mp_obj_new_float(st.max_bk),
        mp_obj_new_int(st.haz_hit), mp_obj_new_float(st.haz_d),
        mp_obj_new_float(st.haz_z0), mp_obj_new_float(st.haz_z1),
        mp_obj_new_int(st.yaw_aligning), mp_obj_new_int(st.offb_active),
    };
    return mp_obj_new_tuple(15, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_nav_status_obj, mod_sentai_nav_status);

static const mp_rom_map_elem_t sentai_nav_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),   MP_ROM_QSTR(MP_QSTR_nav) },
    { MP_ROM_QSTR(MP_QSTR_start),      MP_ROM_PTR(&mod_sentai_nav_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),       MP_ROM_PTR(&mod_sentai_nav_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_running),    MP_ROM_PTR(&mod_sentai_nav_running_obj) },
    { MP_ROM_QSTR(MP_QSTR_config),     MP_ROM_PTR(&mod_sentai_nav_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_goto),       MP_ROM_PTR(&mod_sentai_nav_goto_obj) },
    { MP_ROM_QSTR(MP_QSTR_waypoints),  MP_ROM_PTR(&mod_sentai_nav_waypoints_obj) },
    { MP_ROM_QSTR(MP_QSTR_yaw),        MP_ROM_PTR(&mod_sentai_nav_yaw_obj) },
    { MP_ROM_QSTR(MP_QSTR_helix),      MP_ROM_PTR(&mod_sentai_nav_helix_obj) },
    { MP_ROM_QSTR(MP_QSTR_follow),     MP_ROM_PTR(&mod_sentai_nav_follow_obj) },
    { MP_ROM_QSTR(MP_QSTR_hold),       MP_ROM_PTR(&mod_sentai_nav_hold_obj) },
    { MP_ROM_QSTR(MP_QSTR_status),     MP_ROM_PTR(&mod_sentai_nav_status_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_nav_globals, sentai_nav_globals_table);

static const mp_obj_module_t sentai_nav_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_nav_globals,
};
