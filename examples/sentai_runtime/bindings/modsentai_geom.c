// modsentai_geom.c -- MicroPython bindings for sentai.geom (Unified 3D Geometry + Plane+Parallax Relief).

#include "sentai_geom.h"
#include "sentai_relief.h"
extern void sentai_link_anchor_home(void);
extern void sentai_prep_gray_hi_enable(int on);

static mp_obj_t mod_sentai_geom_start(size_t n_args, const mp_obj_t *args) {
    int mask = (n_args >= 1) ? mp_obj_get_int(args[0]) : 3;
    return mp_obj_new_int(sentai_geom_task_start(mask));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_start_obj, 0, 1, mod_sentai_geom_start);

static mp_obj_t mod_sentai_geom_stop(void) {
    return mp_obj_new_int(sentai_geom_task_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_stop_obj, mod_sentai_geom_stop);

static mp_obj_t mod_sentai_geom_running(void) {
    return mp_obj_new_bool(sentai_geom_task_running() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_running_obj, mod_sentai_geom_running);

static mp_obj_t mod_sentai_geom_set_mode(size_t n_args, const mp_obj_t *args) {
    int mode = mp_obj_get_int(args[0]);
    int mask = (n_args >= 2) ? mp_obj_get_int(args[1]) : -1;
    return mp_obj_new_int(sentai_geom_task_set_mode(mode, mask));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_set_mode_obj, 1, 2, mod_sentai_geom_set_mode);

static mp_obj_t mod_sentai_geom_hx_start(size_t n_args, const mp_obj_t *args) {
    int n_turns = (n_args >= 1) ? mp_obj_get_int(args[0]) : 3;
    int dur_ms  = (n_args >= 2) ? mp_obj_get_int(args[1]) : 30000;
    int max_t1  = (n_args >= 3) ? mp_obj_get_int(args[2]) : 14;
    return mp_obj_new_int(sentai_geom_task_hx_start(n_turns, dur_ms, max_t1));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_hx_start_obj, 0, 3, mod_sentai_geom_hx_start);

static mp_obj_t mod_sentai_geom_hx_solve_bg(void) {
    return mp_obj_new_int(sentai_geom_task_hx_solve_bg());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_hx_solve_bg_obj, mod_sentai_geom_hx_solve_bg);

static mp_obj_t mod_sentai_geom_anchor_home(void) {
    sentai_link_anchor_home();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_anchor_home_obj, mod_sentai_geom_anchor_home);

// sentai.geom.status() -> (running, mode, last_ms, nav_cols, land_haz, land_flat,
//                          hx_n1, hx_n2, hx_done, hx_new_vox, hx_solve_ms, pairs_c0, pairs_c1, vis_agl, z_surf)
static mp_obj_t mod_sentai_geom_status(void) {
    sentai_geom_status_t st;
    sentai_geom_task_status(&st);
    mp_obj_t tup[15] = {
        mp_obj_new_int(st.running), mp_obj_new_int(st.mode), mp_obj_new_int(st.last_ms),
        mp_obj_new_int(st.nav_cols), mp_obj_new_int(st.land_haz), mp_obj_new_int(st.land_flat),
        mp_obj_new_int(st.hx_n1), mp_obj_new_int(st.hx_n2), mp_obj_new_int(st.hx_done),
        mp_obj_new_int(st.hx_new_vox), mp_obj_new_int(st.hx_solve_ms),
        mp_obj_new_int_from_uint(st.pairs_c0), mp_obj_new_int_from_uint(st.pairs_c1),
        mp_obj_new_float(st.vis_agl), mp_obj_new_float(st.z_surf),
    };
    return mp_obj_new_tuple(15, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_status_obj, mod_sentai_geom_status);

static mp_obj_t mod_sentai_geom_clear(void) {
    if (sentai_geom_lock(100)) {
        sentai_geom_clear();
        sentai_geom_unlock();
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_clear_obj, mod_sentai_geom_clear);

static mp_obj_t mod_sentai_geom_clear_land(void) {
    if (sentai_geom_lock(100)) {
        sentai_geom_clear_land();
        sentai_geom_unlock();
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_clear_land_obj, mod_sentai_geom_clear_land);

static mp_obj_t mod_sentai_geom_reset_kf(void) {
    if (sentai_geom_lock(100)) {
        sentai_geom_reset_kf();
        sentai_geom_unlock();
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_reset_kf_obj, mod_sentai_geom_reset_kf);

static mp_obj_t mod_sentai_geom_hx_clear(void) {
    if (sentai_geom_lock(100)) {
        sentai_geom_hx_clear();
        sentai_geom_unlock();
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_hx_clear_obj, mod_sentai_geom_hx_clear);

static mp_obj_t mod_sentai_geom_hx_push(size_t n_args, const mp_obj_t *args) {
    int is_t2 = mp_obj_get_int(args[0]);
    float alt = (float)mp_obj_get_float(args[1]);
    float yaw = (float)mp_obj_get_float(args[2]);
    float lx  = (float)mp_obj_get_float(args[3]);
    float ly  = (float)mp_obj_get_float(args[4]);
    float p   = (n_args >= 6) ? (float)mp_obj_get_float(args[5]) : 0.0f;
    float r   = (n_args >= 7) ? (float)mp_obj_get_float(args[6]) : 0.0f;
    uint32_t seq = 0;
    int rc = -4;
    if (sentai_geom_lock(50)) {
        rc = sentai_geom_hx_push(is_t2, alt, yaw, lx, ly, p, r, &seq);
        sentai_geom_unlock();
    }
    mp_obj_t tup[2] = { mp_obj_new_int(rc), mp_obj_new_int_from_uint(seq) };
    return mp_obj_new_tuple(2, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_hx_push_obj, 5, 7, mod_sentai_geom_hx_push);

static mp_obj_t mod_sentai_geom_hx_solve(mp_obj_t idx_obj) {
    // Parse args before acquiring sentai_geom_lock so TypeError cannot leak the lock (C-16).
    int idx = mp_obj_get_int(idx_obj);
    int nv = 0;
    float dy = 0.0f;
    int nh = 0;
    if (sentai_geom_lock(100)) {
        nh = sentai_geom_hx_solve_step(idx, &nv, &dy);
        sentai_geom_unlock();
    }
    mp_obj_t tup[3] = { mp_obj_new_int(nh), mp_obj_new_int(nv), mp_obj_new_float(dy) };
    return mp_obj_new_tuple(3, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_geom_hx_solve_obj, mod_sentai_geom_hx_solve);

static mp_obj_t mod_sentai_geom_hx_counts(void) {
    int n1 = 0, n2 = 0;
    if (sentai_geom_lock(50)) {
        sentai_geom_hx_counts(&n1, &n2);
        sentai_geom_unlock();
    }
    mp_obj_t tup[2] = { mp_obj_new_int(n1), mp_obj_new_int(n2) };
    return mp_obj_new_tuple(2, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_hx_counts_obj, mod_sentai_geom_hx_counts);

static mp_obj_t mod_sentai_geom_step(size_t n_args, const mp_obj_t *args) {
    float alt   = (float)mp_obj_get_float(args[0]);
    float lx    = (float)mp_obj_get_float(args[1]);
    float ly    = (float)mp_obj_get_float(args[2]);
    float yaw   = (float)mp_obj_get_float(args[3]);
    float pitch = (float)mp_obj_get_float(args[4]);
    float roll  = (float)mp_obj_get_float(args[5]);
    uint32_t now_ms = (uint32_t)mp_obj_get_int(args[6]);
    int mask = (n_args >= 8) ? mp_obj_get_int(args[7]) : 3;
    int hc0 = 0, hc1 = 0, ran = 0;
    float vagl = alt, zsurf = 0.0f;
    if (sentai_geom_lock(50)) {
        ran = sentai_geom_step(alt, lx, ly, yaw, pitch, roll, now_ms, mask, &hc0, &hc1, &vagl, &zsurf);
        sentai_geom_unlock();
    }
    mp_obj_t tup[5] = {
        mp_obj_new_int(ran), mp_obj_new_int(hc0), mp_obj_new_int(hc1),
        mp_obj_new_float(vagl), mp_obj_new_float(zsurf)
    };
    return mp_obj_new_tuple(5, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_step_obj, 7, 8, mod_sentai_geom_step);

static mp_obj_t mod_sentai_geom_pop_nav(size_t n_args, const mp_obj_t *args) {
    int max_n = (n_args >= 1) ? mp_obj_get_int(args[0]) : 16;
    if (max_n > 64) max_n = 64;
    if (max_n < 1) max_n = 1;
    sentai_geom_box_t buf[64];
    int n = 0;
    if (sentai_geom_lock(50)) {
        n = sentai_geom_pop_nav_dirty(buf, max_n);
        sentai_geom_unlock();
    }
    mp_obj_t lst = mp_obj_new_list(0, NULL);
    for (int i = 0; i < n; ++i) {
        mp_obj_t tup[4] = {
            mp_obj_new_int(buf[i].gn), mp_obj_new_int(buf[i].ge),
            mp_obj_new_float(buf[i].z0), mp_obj_new_float(buf[i].z1)
        };
        mp_obj_list_append(lst, mp_obj_new_tuple(4, tup));
    }
    return lst;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_pop_nav_obj, 0, 1, mod_sentai_geom_pop_nav);

static mp_obj_t mod_sentai_geom_all_nav(size_t n_args, const mp_obj_t *args) {
    int max_n = (n_args >= 1) ? mp_obj_get_int(args[0]) : 256;
    if (max_n > 256) max_n = 256;
    if (max_n < 1) max_n = 1;
    static sentai_geom_box_t buf[256];
    int n = 0;
    if (sentai_geom_lock(80)) {
        n = sentai_geom_all_nav_boxes(buf, max_n);
        sentai_geom_unlock();
    }
    mp_obj_t lst = mp_obj_new_list(0, NULL);
    for (int i = 0; i < n; ++i) {
        mp_obj_t tup[4] = {
            mp_obj_new_int(buf[i].gn), mp_obj_new_int(buf[i].ge),
            mp_obj_new_float(buf[i].z0), mp_obj_new_float(buf[i].z1)
        };
        mp_obj_list_append(lst, mp_obj_new_tuple(4, tup));
    }
    return lst;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_all_nav_obj, 0, 1, mod_sentai_geom_all_nav);

static mp_obj_t mod_sentai_geom_pop_land(size_t n_args, const mp_obj_t *args) {
    int mh = (n_args >= 1) ? mp_obj_get_int(args[0]) : 16;
    int mf = (n_args >= 2) ? mp_obj_get_int(args[1]) : 24;
    if (mh > 64) mh = 64;
    if (mf > 64) mf = 64;
    sentai_geom_box_t hb[64];
    sentai_geom_flat_t fb[64];
    int nf = 0, nh = 0;
    if (sentai_geom_lock(50)) {
        nh = sentai_geom_pop_land_dirty(hb, mh, fb, mf, &nf);
        sentai_geom_unlock();
    }
    mp_obj_t lh = mp_obj_new_list(0, NULL);
    for (int i = 0; i < nh; ++i) {
        mp_obj_t tup[4] = {
            mp_obj_new_int(hb[i].gn), mp_obj_new_int(hb[i].ge),
            mp_obj_new_float(hb[i].z0), mp_obj_new_float(hb[i].z1)
        };
        mp_obj_list_append(lh, mp_obj_new_tuple(4, tup));
    }
    mp_obj_t lf = mp_obj_new_list(0, NULL);
    for (int i = 0; i < nf; ++i) {
        mp_obj_t tup[3] = {
            mp_obj_new_int(fb[i].gn), mp_obj_new_int(fb[i].ge),
            mp_obj_new_float(fb[i].z_surf)
        };
        mp_obj_list_append(lf, mp_obj_new_tuple(3, tup));
    }
    mp_obj_t out[2] = { lh, lf };
    return mp_obj_new_tuple(2, out);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_pop_land_obj, 0, 2, mod_sentai_geom_pop_land);

static mp_obj_t mod_sentai_geom_stats(void) {
    sentai_geom_stats_t st;
    memset(&st, 0, sizeof(st));
    if (sentai_geom_lock(50)) {
        sentai_geom_stats(&st);
        sentai_geom_unlock();
    }
    mp_obj_t tup[8] = {
        mp_obj_new_int(st.nav_vox), mp_obj_new_int(st.nav_cols),
        mp_obj_new_int(st.land_haz), mp_obj_new_int(st.land_flat),
        mp_obj_new_int_from_uint(st.pairs_c0), mp_obj_new_int_from_uint(st.pairs_c1),
        mp_obj_new_float(st.vis_agl), mp_obj_new_float(st.z_surf)
    };
    return mp_obj_new_tuple(8, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_stats_obj, mod_sentai_geom_stats);

static mp_obj_t mod_sentai_geom_fwd_hazard(size_t n_args, const mp_obj_t *args) {
    float lx   = (float)mp_obj_get_float(args[0]);
    float ly   = (float)mp_obj_get_float(args[1]);
    float alt  = (float)mp_obj_get_float(args[2]);
    float yaw  = (float)mp_obj_get_float(args[3]);
    float look = (n_args >= 5) ? (float)mp_obj_get_float(args[4]) : 9.0f;
    float hw   = (n_args >= 6) ? (float)mp_obj_get_float(args[5]) : 2.6f;
    float d = 0.0f, z0 = 0.0f, z1 = 0.0f;
    int hit = 0;
    if (sentai_geom_lock(40)) {
        hit = sentai_geom_fwd_hazard(lx, ly, alt, yaw, look, hw, &d, &z0, &z1);
        sentai_geom_unlock();
    }
    if (!hit) return mp_const_none;
    mp_obj_t tup[3] = { mp_obj_new_float(d), mp_obj_new_float(z0), mp_obj_new_float(z1) };
    return mp_obj_new_tuple(3, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_fwd_hazard_obj, 4, 6, mod_sentai_geom_fwd_hazard);

static mp_obj_t mod_sentai_geom_pick_pad(size_t n_args, const mp_obj_t *args) {
    float cx = (float)mp_obj_get_float(args[0]);
    float cy = (float)mp_obj_get_float(args[1]);
    float mr = (n_args >= 3) ? (float)mp_obj_get_float(args[2]) : 7.0f;
    float extra[160];
    int ne = 0;
    if (n_args >= 4 && args[3] != mp_const_none) {
        size_t len = 0;
        mp_obj_t *items = NULL;
        mp_obj_get_array(args[3], &len, &items);
        for (size_t i = 0; i < len && ne < 80; ++i) {
            size_t tlen = 0;
            mp_obj_t *titems = NULL;
            mp_obj_get_array(items[i], &tlen, &titems);
            if (tlen >= 2) {
                extra[2 * ne]     = (float)mp_obj_get_float(titems[0]);
                extra[2 * ne + 1] = (float)mp_obj_get_float(titems[1]);
                ne++;
            }
        }
    }
    float px = cx, py = cy, clr = 9.9f, zs = 0.0f;
    if (sentai_geom_lock(100)) {
        sentai_geom_pick_pad(cx, cy, mr, extra, ne, &px, &py, &clr, &zs);
        sentai_geom_unlock();
    }
    mp_obj_t tup[4] = {
        mp_obj_new_float(px), mp_obj_new_float(py),
        mp_obj_new_float(clr), mp_obj_new_float(zs)
    };
    return mp_obj_new_tuple(4, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_pick_pad_obj, 2, 4, mod_sentai_geom_pick_pad);

// sentai.geom.hx_cov() -> (cov_t2, n_bins, mask_t1, mask_t2, miss_deg)
static mp_obj_t mod_sentai_geom_hx_cov(void) {
    uint32_t m1 = 0, m2 = 0;
    int nb = 18;
    float md = -1.0f;
    int cov = sentai_geom_hx_cov(&m1, &m2, &nb, &md);
    mp_obj_t tup[5] = {
        mp_obj_new_int(cov), mp_obj_new_int(nb),
        mp_obj_new_int_from_uint(m1), mp_obj_new_int_from_uint(m2),
        mp_obj_new_float(md)
    };
    return mp_obj_new_tuple(5, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_hx_cov_obj, mod_sentai_geom_hx_cov);

// sentai.geom.land_cov(cx, cy, max_r=10.0) -> (cov_n, mask8, verified_cells, miss_deg)
static mp_obj_t mod_sentai_geom_land_cov(size_t n_args, const mp_obj_t *args) {
    float cx = (float)mp_obj_get_float(args[0]);
    float cy = (float)mp_obj_get_float(args[1]);
    float mr = (n_args > 2) ? (float)mp_obj_get_float(args[2]) : 10.0f;
    uint8_t mask = 0;
    int vcells = 0;
    float md = -1.0f;
    int cov = 0;
    if (sentai_geom_lock(80)) {
        cov = sentai_geom_land_cov(cx, cy, mr, &mask, &vcells, &md);
        sentai_geom_unlock();
    }
    mp_obj_t tup[4] = {
        mp_obj_new_int(cov), mp_obj_new_int(mask),
        mp_obj_new_int(vcells), mp_obj_new_float(md)
    };
    return mp_obj_new_tuple(4, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_land_cov_obj, 2, 3, mod_sentai_geom_land_cov);

// =========================================================================
// Unified Plane+Parallax Ground Relief API (sentai_relief_task.cc, EXP-s289)
// Replaces the legacy sentai.flow.gray_snap(..., 7..10) debug backdoor.
// =========================================================================

// sentai.geom.relief_start(div_cam0=3, div_cam1=0) -> int (0 = ok, <0 = error)
static mp_obj_t mod_sentai_geom_relief_start(size_t n_args, const mp_obj_t *args) {
    int d0 = (n_args >= 1) ? mp_obj_get_int(args[0]) : 3;
    int d1 = (n_args >= 2) ? mp_obj_get_int(args[1]) : 0;
    if (d0 < 1) d0 = 1;
    if (d0 > 15) d0 = 15;
    if (d1 < 0) d1 = 0;
    if (d1 > 15) d1 = 15;
    sentai_prep_gray_hi_enable(1);
    int rc = sentai_relief_task_start((d0 & 15) | ((d1 & 15) << 4));
    if (rc < 0) {
        sentai_prep_gray_hi_enable(0);
    }
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_relief_start_obj, 0, 2, mod_sentai_geom_relief_start);

// sentai.geom.relief_stop() -> int (0 = ok)
static mp_obj_t mod_sentai_geom_relief_stop(void) {
    int rc = sentai_relief_task_stop();
    sentai_prep_gray_hi_enable(0);
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_relief_stop_obj, mod_sentai_geom_relief_stop);

// sentai.geom.relief_running() -> bool
static mp_obj_t mod_sentai_geom_relief_running(void) {
    return mp_obj_new_bool(sentai_relief_task_running() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_relief_running_obj, mod_sentai_geom_relief_running);

// sentai.geom.relief_stats(cam=0) -> 20-tuple (cam 0 nadir) or 10-tuple (cam 1 forward)
static mp_obj_t mod_sentai_geom_relief_stats(size_t n_args, const mp_obj_t *args) {
    int cam = (n_args >= 1) ? mp_obj_get_int(args[0]) : 0;
    if (cam == 1) {
        uint32_t sf[10];
        memset(sf, 0, sizeof(sf));
        sentai_relief_task_stats_fwd(sf);
        mp_obj_t tf[10];
        for (int i = 0; i < 10; ++i) tf[i] = mp_obj_new_int_from_uint(sf[i]);
        return mp_obj_new_tuple(10, tf);
    }
    uint32_t st[20];
    memset(st, 0, sizeof(st));
    sentai_relief_task_stats(st);
    mp_obj_t tup[20];
    for (int i = 0; i < 20; ++i) tup[i] = mp_obj_new_int_from_uint(st[i]);
    return mp_obj_new_tuple(20, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_relief_stats_obj, 0, 1, mod_sentai_geom_relief_stats);

// sentai.geom.relief_origin() -> (n0_m, e0_m)
static mp_obj_t mod_sentai_geom_relief_origin(void) {
    float n0 = (float)sentai_relief_task_origin_cm(0) * 0.01f;
    float e0 = (float)sentai_relief_task_origin_cm(1) * 0.01f;
    mp_obj_t tup[2] = { mp_obj_new_float(n0), mp_obj_new_float(e0) };
    return mp_obj_new_tuple(2, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_geom_relief_origin_obj, mod_sentai_geom_relief_origin);

// sentai.geom.relief_cell(gi, gj, pct=90, min_count=2) -> (height_m_or_None, is_safe_bool)
static mp_obj_t mod_sentai_geom_relief_cell(size_t n_args, const mp_obj_t *args) {
    int gi = mp_obj_get_int(args[0]);
    int gj = mp_obj_get_int(args[1]);
    int pct = (n_args >= 3) ? mp_obj_get_int(args[2]) : 90;
    int min_c = (n_args >= 4) ? mp_obj_get_int(args[3]) : 2;
    if (pct < 1 || pct > 100) pct = 90;
    if (min_c < 1) min_c = 1;
    float h_m = 0.0f;
    int safe = 0;
    int rc = sentai_relief_task_cell(gi, gj, pct, min_c, &h_m, &safe);
    mp_obj_t tup[2] = {
        (rc == 1) ? mp_obj_new_float(h_m) : mp_const_none,
        mp_obj_new_bool(safe != 0),
    };
    return mp_obj_new_tuple(2, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_relief_cell_obj, 2, 4, mod_sentai_geom_relief_cell);

// sentai.geom.relief_pick_pad(ref_n, ref_e, max_r=0.0, extra_xy=None, excl_r=2.0) -> (pad_n, pad_e, side_m) or None
static mp_obj_t mod_sentai_geom_relief_pick_pad(size_t n_args, const mp_obj_t *args) {
    float ref_n = (float)mp_obj_get_float(args[0]);
    float ref_e = (float)mp_obj_get_float(args[1]);
    float max_r = (n_args >= 3) ? (float)mp_obj_get_float(args[2]) : 0.0f;
    float extra[160];
    int ne = 0;
    if (n_args >= 4 && args[3] != mp_const_none) {
        size_t len = 0;
        mp_obj_t *items = NULL;
        mp_obj_get_array(args[3], &len, &items);
        for (size_t i = 0; i < len && ne < 80; ++i) {
            size_t tlen = 0;
            mp_obj_t *titems = NULL;
            mp_obj_get_array(items[i], &tlen, &titems);
            if (tlen >= 2) {
                extra[2 * ne]     = (float)mp_obj_get_float(titems[0]);
                extra[2 * ne + 1] = (float)mp_obj_get_float(titems[1]);
                ne++;
            }
        }
    }
    float excl_r = (n_args >= 5) ? (float)mp_obj_get_float(args[4]) : 2.0f;
    float pn = ref_n, pe = ref_e, side_m = 0.0f;
    int side_cells = sentai_relief_task_pick_pad(ref_n, ref_e, max_r,
                                                 ne > 0 ? extra : NULL, ne, excl_r,
                                                 &pn, &pe, &side_m);
    if (side_cells <= 0) return mp_const_none;
    mp_obj_t tup[3] = {
        mp_obj_new_float(pn),
        mp_obj_new_float(pe),
        mp_obj_new_float(side_m),
    };
    return mp_obj_new_tuple(3, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_relief_pick_pad_obj, 2, 5, mod_sentai_geom_relief_pick_pad);

// sentai.geom.relief_dense([enable]) -> bool
static mp_obj_t mod_sentai_geom_relief_dense(size_t n_args, const mp_obj_t *args) {
    int en = (n_args >= 1) ? (mp_obj_is_true(args[0]) ? 1 : 0) : -1;
    return mp_obj_new_bool(sentai_relief_task_dense(en) != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_geom_relief_dense_obj, 0, 1, mod_sentai_geom_relief_dense);

// sentai.geom.relief_info(what) -> int
static mp_obj_t mod_sentai_geom_relief_info(mp_obj_t what_obj) {
    return mp_obj_new_int(sentai_relief_task_info(mp_obj_get_int(what_obj)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_geom_relief_info_obj, mod_sentai_geom_relief_info);

// sentai.geom.relief_cfg([mode=..., adaptive=..., pose_lag_ms=..., min_gap_ms=...,
//                         step_min=..., max_omega_dps=...]) -> dict
static mp_obj_t mod_sentai_geom_relief_cfg(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    (void)pos_args;
    if (n_args > 0) {
        mp_raise_TypeError(MP_ERROR_TEXT("relief_cfg takes keyword arguments only"));
    }
    if (kw_args && kw_args->used > 0) {
        int mode = -1, adaptive = -1, pose_lag_ms = -1, min_gap_ms = -1;
        float step_min = (float)NAN, max_omega_dps = (float)NAN;
        mp_map_elem_t *e;
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_mode), MP_MAP_LOOKUP);
        if (e) {
            if (mp_obj_is_str(e->value)) {
                const char *ms = mp_obj_str_get_str(e->value);
                if (strcmp(ms, "hil") == 0) mode = 1;
                else if (strcmp(ms, "real") == 0) mode = 2;
                else if (strcmp(ms, "auto") == 0) mode = 0;
                else mp_raise_ValueError(MP_ERROR_TEXT("mode must be 'auto', 'hil', or 'real'"));
            } else {
                mode = mp_obj_get_int(e->value);
            }
        }
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_adaptive), MP_MAP_LOOKUP);
        if (e) adaptive = mp_obj_is_true(e->value) ? 1 : 0;
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_pose_lag_ms), MP_MAP_LOOKUP);
        if (e) pose_lag_ms = mp_obj_get_int(e->value);
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_min_gap_ms), MP_MAP_LOOKUP);
        if (e) min_gap_ms = mp_obj_get_int(e->value);
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_step_min), MP_MAP_LOOKUP);
        if (e) step_min = (float)mp_obj_get_float(e->value);
        e = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_max_omega_dps), MP_MAP_LOOKUP);
        if (e) max_omega_dps = (float)mp_obj_get_float(e->value);
        sentai_relief_task_set_cfg(mode, adaptive, pose_lag_ms, min_gap_ms, step_min, max_omega_dps);
    }
    sentai_relief_cfg_t c;
    memset(&c, 0, sizeof(c));
    sentai_relief_task_get_cfg(&c);
    mp_obj_t d = mp_obj_new_dict(14);
    const char *prof = c.active_profile ? "hil" : "real";
    const char *mstr = (c.mode == 1) ? "hil" : ((c.mode == 2) ? "real" : "auto");
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_profile),       mp_obj_new_str(prof, strlen(prof)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_mode),          mp_obj_new_str(mstr, strlen(mstr)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_ini),           mp_obj_new_bool(c.ini_loaded != 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_adaptive),      mp_obj_new_bool(c.adaptive != 0));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_pose_lag_ms),   mp_obj_new_int_from_uint(c.pose_lag_ms));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_min_gap_ms),    mp_obj_new_int_from_uint(c.min_gap_ms));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_step_min),      mp_obj_new_float(c.step_min));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_max_omega_dps), mp_obj_new_float(c.max_omega_dps));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_yaw_off_deg),   mp_obj_new_float(c.yaw_off_deg));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_u_off),         mp_obj_new_float(c.cam0_u_off));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_v_off),         mp_obj_new_float(c.cam0_v_off));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_spat_skips),    mp_obj_new_int_from_uint(c.spat_skips));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_ang_skips),     mp_obj_new_int_from_uint(c.ang_skips));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_gap_skips),     mp_obj_new_int_from_uint(c.gap_skips));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_sentai_geom_relief_cfg_obj, 0, mod_sentai_geom_relief_cfg);

static const mp_rom_map_elem_t sentai_geom_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),       MP_ROM_QSTR(MP_QSTR_geom) },
    { MP_ROM_QSTR(MP_QSTR_start),          MP_ROM_PTR(&mod_sentai_geom_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),           MP_ROM_PTR(&mod_sentai_geom_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_running),        MP_ROM_PTR(&mod_sentai_geom_running_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_mode),       MP_ROM_PTR(&mod_sentai_geom_set_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_start),       MP_ROM_PTR(&mod_sentai_geom_hx_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_solve_bg),    MP_ROM_PTR(&mod_sentai_geom_hx_solve_bg_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_cov),         MP_ROM_PTR(&mod_sentai_geom_hx_cov_obj) },
    { MP_ROM_QSTR(MP_QSTR_land_cov),       MP_ROM_PTR(&mod_sentai_geom_land_cov_obj) },
    { MP_ROM_QSTR(MP_QSTR_anchor_home),    MP_ROM_PTR(&mod_sentai_geom_anchor_home_obj) },
    { MP_ROM_QSTR(MP_QSTR_status),         MP_ROM_PTR(&mod_sentai_geom_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_clear),          MP_ROM_PTR(&mod_sentai_geom_clear_obj) },
    { MP_ROM_QSTR(MP_QSTR_clear_land),     MP_ROM_PTR(&mod_sentai_geom_clear_land_obj) },
    { MP_ROM_QSTR(MP_QSTR_reset_kf),       MP_ROM_PTR(&mod_sentai_geom_reset_kf_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_clear),       MP_ROM_PTR(&mod_sentai_geom_hx_clear_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_push),        MP_ROM_PTR(&mod_sentai_geom_hx_push_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_solve),       MP_ROM_PTR(&mod_sentai_geom_hx_solve_obj) },
    { MP_ROM_QSTR(MP_QSTR_hx_counts),      MP_ROM_PTR(&mod_sentai_geom_hx_counts_obj) },
    { MP_ROM_QSTR(MP_QSTR_step),           MP_ROM_PTR(&mod_sentai_geom_step_obj) },
    { MP_ROM_QSTR(MP_QSTR_pop_nav),        MP_ROM_PTR(&mod_sentai_geom_pop_nav_obj) },
    { MP_ROM_QSTR(MP_QSTR_all_nav),        MP_ROM_PTR(&mod_sentai_geom_all_nav_obj) },
    { MP_ROM_QSTR(MP_QSTR_pop_land),       MP_ROM_PTR(&mod_sentai_geom_pop_land_obj) },
    { MP_ROM_QSTR(MP_QSTR_stats),          MP_ROM_PTR(&mod_sentai_geom_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_fwd_hazard),     MP_ROM_PTR(&mod_sentai_geom_fwd_hazard_obj) },
    { MP_ROM_QSTR(MP_QSTR_pick_pad),       MP_ROM_PTR(&mod_sentai_geom_pick_pad_obj) },
    // Unified Plane+Parallax Ground Relief (EXP-s289)
    { MP_ROM_QSTR(MP_QSTR_relief_start),    MP_ROM_PTR(&mod_sentai_geom_relief_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_stop),     MP_ROM_PTR(&mod_sentai_geom_relief_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_running),  MP_ROM_PTR(&mod_sentai_geom_relief_running_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_stats),    MP_ROM_PTR(&mod_sentai_geom_relief_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_origin),   MP_ROM_PTR(&mod_sentai_geom_relief_origin_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_cell),     MP_ROM_PTR(&mod_sentai_geom_relief_cell_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_pick_pad), MP_ROM_PTR(&mod_sentai_geom_relief_pick_pad_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_dense),    MP_ROM_PTR(&mod_sentai_geom_relief_dense_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_info),     MP_ROM_PTR(&mod_sentai_geom_relief_info_obj) },
    { MP_ROM_QSTR(MP_QSTR_relief_cfg),      MP_ROM_PTR(&mod_sentai_geom_relief_cfg_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_geom_globals, sentai_geom_globals_table);

static const mp_obj_module_t sentai_geom_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_geom_globals,
};
