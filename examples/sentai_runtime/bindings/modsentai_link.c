// ============== sentai.link — MAVLink telemetry bridge ==============
// This file is #include'd from modsentai.c — do NOT compile separately.

// sentai.link.init(baudrate=57600, sysid=1, compid=191) -> int
static mp_obj_t mod_sentai_link_init(size_t n_args, const mp_obj_t *args) {
    uint32_t baudrate = (n_args > 0) ? (uint32_t)mp_obj_get_int(args[0]) : 57600;
    uint8_t sysid = (n_args > 1) ? (uint8_t)mp_obj_get_int(args[1]) : 1;
    uint8_t compid = (n_args > 2) ? (uint8_t)mp_obj_get_int(args[2]) : 191;
    if (sentai_console_get_target() != 0) {
        mp_raise_msg(&mp_type_OSError,
            MP_ERROR_TEXT("REPL must be on USB: call sentai.console('usb')"));
    }
    int cur = sentai_uart_owner();
    if (cur != 0 && cur != 2) {
        mp_raise_msg_varg(&mp_type_OSError,
            MP_ERROR_TEXT("LPUART6 owned by %s: stop it first"),
            sentai_uart_owner_name(cur));
    }
    int rc = sentai_link_init(baudrate, sysid, compid);
    if (rc == -4) {
        mp_raise_msg_varg(&mp_type_OSError,
            MP_ERROR_TEXT("LPUART6 owned by %s: stop it first"),
            sentai_uart_owner_name(sentai_uart_owner()));
    }
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_init_obj, 0, 3, mod_sentai_link_init);

// sentai.link.stop() -> int
static mp_obj_t mod_sentai_link_stop(void) {
    return mp_obj_new_int(sentai_link_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_stop_obj, mod_sentai_link_stop);

// sentai.link.debug(level) -> None
// 0=off, 1=TX/RX summary on console, 2=+hex dump
extern void sentai_link_set_debug(int level);
static mp_obj_t mod_sentai_link_debug(mp_obj_t level_obj) {
    sentai_link_set_debug(mp_obj_get_int(level_obj));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_link_debug_obj, mod_sentai_link_debug);

// sentai.link.heartbeat(type=18) -> int
// type 18 = MAV_TYPE_ONBOARD_CONTROLLER
static mp_obj_t mod_sentai_link_heartbeat(size_t n_args, const mp_obj_t *args) {
    uint8_t type = (n_args > 0) ? (uint8_t)mp_obj_get_int(args[0]) : 18;
    return mp_obj_new_int(sentai_link_send_heartbeat(type));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_heartbeat_obj, 0, 1, mod_sentai_link_heartbeat);

// sentai.link.send(text, severity=6) -> int
static mp_obj_t mod_sentai_link_send(size_t n_args, const mp_obj_t *args) {
    const char* text = mp_obj_str_get_str(args[0]);
    uint8_t severity = (n_args > 1) ? (uint8_t)mp_obj_get_int(args[1]) : 6;
    return mp_obj_new_int(sentai_link_send_statustext(severity, text));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_send_obj, 1, 2, mod_sentai_link_send);

// sentai.link.send_detection(...) -> int
// Args: sensor_id, track_id, alarm_type, timestamp, seq,
//       x, y, w, h, conf, class_id,
//       gx_cm=0, gy_cm=0, width_cm=0,
//       severity=6
static mp_obj_t mod_sentai_link_send_detection(size_t n_args, const mp_obj_t *args) {
    uint32_t sensor_id = (uint32_t)mp_obj_get_int(args[0]);
    uint32_t track_id  = (uint32_t)mp_obj_get_int(args[1]);
    uint32_t alarm_type = (uint32_t)mp_obj_get_int(args[2]);
    uint32_t timestamp = (uint32_t)mp_obj_get_int(args[3]);
    uint32_t seq       = (uint32_t)mp_obj_get_int(args[4]);
    uint8_t x = (uint8_t)mp_obj_get_int(args[5]);
    uint8_t y = (uint8_t)mp_obj_get_int(args[6]);
    uint8_t w = (uint8_t)mp_obj_get_int(args[7]);
    uint8_t h = (uint8_t)mp_obj_get_int(args[8]);
    uint32_t conf = (uint32_t)mp_obj_get_int(args[9]);
    uint32_t class_id = (uint32_t)mp_obj_get_int(args[10]);
    int32_t gx_cm = 0;
    int32_t gy_cm = 0;
    int16_t width_cm = 0;
    uint8_t severity = 6;
    if (n_args > 11) gx_cm = (int32_t)mp_obj_get_int(args[11]);
    if (n_args > 12) gy_cm = (int32_t)mp_obj_get_int(args[12]);
    if (n_args > 13) width_cm = (int16_t)mp_obj_get_int(args[13]);
    if (n_args > 14) severity = (uint8_t)mp_obj_get_int(args[14]);
    return mp_obj_new_int(sentai_link_send_vision(
        sensor_id, track_id, alarm_type, timestamp, seq,
        x, y, w, h, conf, class_id,
        gx_cm, gy_cm, width_cm, severity));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_send_detection_obj, 11, 15, mod_sentai_link_send_detection);

// sentai.link.send_update(...) -> int
// Args: sensor_id, track_id, alarm_type, timestamp, seq,
//       x, y, w, h, conf, age,
//       gx_cm=0, gy_cm=0,
//       severity=6
static mp_obj_t mod_sentai_link_send_update(size_t n_args, const mp_obj_t *args) {
    uint32_t sensor_id = (uint32_t)mp_obj_get_int(args[0]);
    uint32_t track_id  = (uint32_t)mp_obj_get_int(args[1]);
    uint32_t alarm_type = (uint32_t)mp_obj_get_int(args[2]);
    uint32_t timestamp = (uint32_t)mp_obj_get_int(args[3]);
    uint32_t seq       = (uint32_t)mp_obj_get_int(args[4]);
    uint8_t x = (uint8_t)mp_obj_get_int(args[5]);
    uint8_t y = (uint8_t)mp_obj_get_int(args[6]);
    uint8_t w = (uint8_t)mp_obj_get_int(args[7]);
    uint8_t h = (uint8_t)mp_obj_get_int(args[8]);
    uint32_t conf = (uint32_t)mp_obj_get_int(args[9]);
    uint32_t age  = (uint32_t)mp_obj_get_int(args[10]);
    int32_t gx_cm = (n_args > 11) ? (int32_t)mp_obj_get_int(args[11]) : 0;
    int32_t gy_cm = (n_args > 12) ? (int32_t)mp_obj_get_int(args[12]) : 0;
    uint8_t severity = (n_args > 13) ? (uint8_t)mp_obj_get_int(args[13]) : 6;
    return mp_obj_new_int(sentai_link_send_vision_update(
        sensor_id, track_id, alarm_type, timestamp, seq,
        x, y, w, h, conf, age,
        gx_cm, gy_cm, severity));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_send_update_obj, 11, 14, mod_sentai_link_send_update);

// sentai.link.send_delete(...) -> int
// Args: sensor_id, track_id, alarm_type, timestamp, seq,
//       reason, age, total_hits,
//       last_gx_cm=0, last_gy_cm=0,
//       severity=6
static mp_obj_t mod_sentai_link_send_delete(size_t n_args, const mp_obj_t *args) {
    uint32_t sensor_id = (uint32_t)mp_obj_get_int(args[0]);
    uint32_t track_id  = (uint32_t)mp_obj_get_int(args[1]);
    uint32_t alarm_type = (uint32_t)mp_obj_get_int(args[2]);
    uint32_t timestamp = (uint32_t)mp_obj_get_int(args[3]);
    uint32_t seq       = (uint32_t)mp_obj_get_int(args[4]);
    uint32_t reason    = (uint32_t)mp_obj_get_int(args[5]);
    uint32_t age       = (uint32_t)mp_obj_get_int(args[6]);
    uint32_t total_hits = (uint32_t)mp_obj_get_int(args[7]);
    int32_t last_gx = (n_args > 8) ? (int32_t)mp_obj_get_int(args[8]) : 0;
    int32_t last_gy = (n_args > 9) ? (int32_t)mp_obj_get_int(args[9]) : 0;
    uint8_t severity = (n_args > 10) ? (uint8_t)mp_obj_get_int(args[10]) : 6;
    return mp_obj_new_int(sentai_link_send_vision_delete(
        sensor_id, track_id, alarm_type, timestamp, seq,
        reason, age, total_hits,
        last_gx, last_gy, severity));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_send_delete_obj, 8, 11, mod_sentai_link_send_delete);

// sentai.link.command(target_sys, target_comp, cmd, conf, p1..p7) -> int
// params are native floats
static mp_obj_t mod_sentai_link_command(size_t n_args, const mp_obj_t *args) {
    uint8_t tsys = (uint8_t)mp_obj_get_int(args[0]);
    uint8_t tcomp = (uint8_t)mp_obj_get_int(args[1]);
    uint16_t cmd = (uint16_t)mp_obj_get_int(args[2]);
    uint8_t conf = (n_args > 3) ? (uint8_t)mp_obj_get_int(args[3]) : 0;
    float p1 = (n_args > 4) ? mp_obj_get_float(args[4]) : 0.0f;
    float p2 = (n_args > 5) ? mp_obj_get_float(args[5]) : 0.0f;
    float p3 = (n_args > 6) ? mp_obj_get_float(args[6]) : 0.0f;
    float p4 = (n_args > 7) ? mp_obj_get_float(args[7]) : 0.0f;
    float p5 = (n_args > 8) ? mp_obj_get_float(args[8]) : 0.0f;
    float p6 = (n_args > 9) ? mp_obj_get_float(args[9]) : 0.0f;
    float p7 = (n_args > 10) ? mp_obj_get_float(args[10]) : 0.0f;
    return mp_obj_new_int(sentai_link_send_command_long(
        tsys, tcomp, cmd, conf, p1, p2, p3, p4, p5, p6, p7));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_command_obj, 3, 11, mod_sentai_link_command);

// sentai.link.obstacle_distance(distances72,
//                               increment_deg=5, min_cm=20, max_cm=800,
//                               increment_f_deg=0.0, angle_offset_deg=0.0,
//                               sensor_type=0, frame=12) -> int
static mp_obj_t mod_sentai_link_obstacle_distance(size_t n_args, const mp_obj_t *args) {
    mp_uint_t n = 0;
    mp_obj_t *items = NULL;
    mp_obj_get_array(args[0], &n, &items);
    if (n != 72) {
        mp_raise_ValueError(MP_ERROR_TEXT("distances must have 72 elements"));
    }

    uint16_t distances[72];
    for (mp_uint_t i = 0; i < 72; ++i) {
        int v = mp_obj_get_int(items[i]);
        if (v < 0) v = 0;
        if (v > 65535) v = 65535;
        distances[i] = (uint16_t)v;
    }

    uint8_t increment_deg = (n_args > 1) ? (uint8_t)mp_obj_get_int(args[1]) : 5;
    uint16_t min_cm = (n_args > 2) ? (uint16_t)mp_obj_get_int(args[2]) : 20;
    uint16_t max_cm = (n_args > 3) ? (uint16_t)mp_obj_get_int(args[3]) : 800;
    float increment_f_deg = (n_args > 4) ? mp_obj_get_float(args[4]) : 0.0f;
    float angle_offset_deg = (n_args > 5) ? mp_obj_get_float(args[5]) : 0.0f;
    uint8_t sensor_type = (n_args > 6) ? (uint8_t)mp_obj_get_int(args[6]) : 0;
    uint8_t frame = (n_args > 7) ? (uint8_t)mp_obj_get_int(args[7]) : 12;

    return mp_obj_new_int(sentai_link_send_obstacle_distance(
        distances,
        increment_deg,
        min_cm,
        max_cm,
        increment_f_deg,
        angle_offset_deg,
        sensor_type,
        frame));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_obstacle_distance_obj, 1, 8,
                                           mod_sentai_link_obstacle_distance);

// sentai.link.obstacles_from_tracker(max_cm=800, min_cm=20,
//                                    h_fov_deg=360.0, increment_deg=5,
//                                    include_lost=0, angle_offset_deg=0.0,
//                                    sensor_type=0, frame=12) -> int
static mp_obj_t mod_sentai_link_obstacles_from_tracker(size_t n_args, const mp_obj_t *args) {
    uint16_t max_cm = (n_args > 0) ? (uint16_t)mp_obj_get_int(args[0]) : 800;
    uint16_t min_cm = (n_args > 1) ? (uint16_t)mp_obj_get_int(args[1]) : 20;
    float h_fov_deg = (n_args > 2) ? mp_obj_get_float(args[2]) : 360.0f;
    uint8_t increment_deg = (n_args > 3) ? (uint8_t)mp_obj_get_int(args[3]) : 5;
    uint8_t include_lost = (n_args > 4) ? (uint8_t)mp_obj_get_int(args[4]) : 0;
    float angle_offset_deg = (n_args > 5) ? mp_obj_get_float(args[5]) : 0.0f;
    uint8_t sensor_type = (n_args > 6) ? (uint8_t)mp_obj_get_int(args[6]) : 0;
    uint8_t frame = (n_args > 7) ? (uint8_t)mp_obj_get_int(args[7]) : 12;

    return mp_obj_new_int(sentai_link_send_obstacles_from_tracker(
        max_cm,
        min_cm,
        h_fov_deg,
        increment_deg,
        include_lost,
        angle_offset_deg,
        sensor_type,
        frame));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_obstacles_from_tracker_obj, 0, 8,
                                           mod_sentai_link_obstacles_from_tracker);

// sentai.link.obstacles_from_points(points,
//                                   radii=None,
//                                   max_cm=800, min_cm=20,
//                                   increment_deg=5, angle_offset_deg=0.0,
//                                   sensor_type=0, frame=12) -> int
// points can be [(x,y), ...] or flat [x0,y0,x1,y1,...]
static mp_obj_t mod_sentai_link_obstacles_from_points(size_t n_args, const mp_obj_t *args) {
    mp_uint_t p_len = 0;
    mp_obj_t *p_items = NULL;
    mp_obj_get_array(args[0], &p_len, &p_items);

    int count = 0;
    int nested_points = 0;
    if (p_len > 0 && (mp_obj_is_type(p_items[0], &mp_type_tuple) ||
                      mp_obj_is_type(p_items[0], &mp_type_list))) {
        nested_points = 1;
        count = (int)p_len;
    } else {
        if ((p_len % 2) != 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("flat points length must be even"));
        }
        count = (int)(p_len / 2);
    }

    int32_t *points_xy = NULL;
    uint16_t *radii = NULL;
    if (count > 0) {
        points_xy = m_new(int32_t, count * 2);
        if (nested_points) {
            for (int i = 0; i < count; ++i) {
                mp_uint_t tlen = 0;
                mp_obj_t *titems = NULL;
                mp_obj_get_array(p_items[i], &tlen, &titems);
                if (tlen < 2) {
                    m_del(int32_t, points_xy, count * 2);
                    mp_raise_ValueError(MP_ERROR_TEXT("each point must have at least 2 elements"));
                }
                points_xy[i * 2 + 0] = (int32_t)mp_obj_get_int(titems[0]);
                points_xy[i * 2 + 1] = (int32_t)mp_obj_get_int(titems[1]);
            }
        } else {
            for (int i = 0; i < count; ++i) {
                points_xy[i * 2 + 0] = (int32_t)mp_obj_get_int(p_items[i * 2 + 0]);
                points_xy[i * 2 + 1] = (int32_t)mp_obj_get_int(p_items[i * 2 + 1]);
            }
        }
    }

    if (n_args > 1 && args[1] != mp_const_none) {
        mp_uint_t r_len = 0;
        mp_obj_t *r_items = NULL;
        mp_obj_get_array(args[1], &r_len, &r_items);
        if ((int)r_len != count) {
            if (points_xy) m_del(int32_t, points_xy, count * 2);
            mp_raise_ValueError(MP_ERROR_TEXT("radii length must match points count"));
        }
        if (count > 0) {
            radii = m_new(uint16_t, count);
            for (int i = 0; i < count; ++i) {
                int v = mp_obj_get_int(r_items[i]);
                if (v < 0) v = 0;
                if (v > 65535) v = 65535;
                radii[i] = (uint16_t)v;
            }
        }
    }

    uint16_t max_cm = (n_args > 2) ? (uint16_t)mp_obj_get_int(args[2]) : 800;
    uint16_t min_cm = (n_args > 3) ? (uint16_t)mp_obj_get_int(args[3]) : 20;
    uint8_t increment_deg = (n_args > 4) ? (uint8_t)mp_obj_get_int(args[4]) : 5;
    float angle_offset_deg = (n_args > 5) ? mp_obj_get_float(args[5]) : 0.0f;
    uint8_t sensor_type = (n_args > 6) ? (uint8_t)mp_obj_get_int(args[6]) : 0;
    uint8_t frame = (n_args > 7) ? (uint8_t)mp_obj_get_int(args[7]) : 12;

    int32_t empty_points[2] = {0, 0};
    int rc = sentai_link_send_obstacles_from_points(
        (count > 0) ? points_xy : empty_points,
        radii,
        count,
        max_cm,
        min_cm,
        increment_deg,
        angle_offset_deg,
        sensor_type,
        frame);

    if (radii) m_del(uint16_t, radii, count);
    if (points_xy) m_del(int32_t, points_xy, count * 2);
    return mp_obj_new_int(rc);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_obstacles_from_points_obj, 1, 8,
                                           mod_sentai_link_obstacles_from_points);

// sentai.link.set_position_target(x, y, z, vx=0.0, vy=0.0, vz=0.0,
//                                 yaw=0.0, yaw_rate=0.0, type_mask=0x0DF8,
//                                 coord_frame=1, target_sys=1, target_comp=1) -> int
static mp_obj_t mod_sentai_link_set_position_target(size_t n_args,
                                                    const mp_obj_t *pos,
                                                    mp_map_t *kw) {
    float x = mp_obj_get_float(pos[0]);
    float y = mp_obj_get_float(pos[1]);
    float z = mp_obj_get_float(pos[2]);
    float vx = (n_args > 3) ? mp_obj_get_float(pos[3]) : 0.0f;
    float vy = (n_args > 4) ? mp_obj_get_float(pos[4]) : 0.0f;
    float vz = (n_args > 5) ? mp_obj_get_float(pos[5]) : 0.0f;
    float yaw = (n_args > 6) ? mp_obj_get_float(pos[6]) : 0.0f;
    float yaw_rate = (n_args > 7) ? mp_obj_get_float(pos[7]) : 0.0f;
    uint16_t type_mask = (n_args > 8) ? (uint16_t)mp_obj_get_int(pos[8]) : 0x0DF8u;
    uint8_t coord_frame = (n_args > 9) ? (uint8_t)mp_obj_get_int(pos[9]) : 1u;
    uint8_t target_sys = (n_args > 10) ? (uint8_t)mp_obj_get_int(pos[10]) : 1u;
    uint8_t target_comp = (n_args > 11) ? (uint8_t)mp_obj_get_int(pos[11]) : 1u;

    if (kw) {
        mp_map_elem_t *e;
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_vx), MP_MAP_LOOKUP);
        if (e) vx = mp_obj_get_float(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_vy), MP_MAP_LOOKUP);
        if (e) vy = mp_obj_get_float(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_vz), MP_MAP_LOOKUP);
        if (e) vz = mp_obj_get_float(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_yaw), MP_MAP_LOOKUP);
        if (e) yaw = mp_obj_get_float(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_yaw_rate), MP_MAP_LOOKUP);
        if (e) yaw_rate = mp_obj_get_float(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_type_mask), MP_MAP_LOOKUP);
        if (e) type_mask = (uint16_t)mp_obj_get_int(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_coord_frame), MP_MAP_LOOKUP);
        if (e) coord_frame = (uint8_t)mp_obj_get_int(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_target_sys), MP_MAP_LOOKUP);
        if (e) target_sys = (uint8_t)mp_obj_get_int(e->value);
        e = mp_map_lookup(kw, MP_OBJ_NEW_QSTR(MP_QSTR_target_comp), MP_MAP_LOOKUP);
        if (e) target_comp = (uint8_t)mp_obj_get_int(e->value);
    }

    return mp_obj_new_int(sentai_link_send_position_target_local_ned(
        target_sys, target_comp, coord_frame, type_mask,
        x, y, z, vx, vy, vz, yaw, yaw_rate));
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_sentai_link_set_position_target_obj, 3,
                                  mod_sentai_link_set_position_target);

// sentai.link.available() -> int
static mp_obj_t mod_sentai_link_available(void) {
    return mp_obj_new_int(sentai_link_available());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_available_obj, mod_sentai_link_available);

// sentai.link.receive(timeout_ms=0) -> dict or None
// Returns dict: {msgid, sysid, compid, seq, len, ...}
// For msgid 30 (ATTITUDE): + time, roll, pitch, yaw, rollspeed, pitchspeed, yawspeed
// For msgid 32 (LOCAL_POSITION_NED): + time, x, y, z, vx, vy, vz (m / m/s)
// For msgid 33 (GLOBAL_POSITION_INT): + time, lat, lon, alt, rel_alt, vx, vy, vz, hdg
// For msgid 76 (COMMAND_LONG): + target_sys, target_comp, command, confirmation, p1..p7
// For msgid 253 (STATUSTEXT): + severity, text, id, chunk_seq
static mp_obj_t mod_sentai_link_receive(size_t n_args, const mp_obj_t *args) {
    int timeout_ms = (n_args > 0) ? mp_obj_get_int(args[0]) : 0;
    if (timeout_ms < 0) timeout_ms = 0;
    link_rx_msg_t rx;
    int got;
    if (timeout_ms == 0)
        got = sentai_link_receive(&rx);
    else
        got = sentai_link_receive_wait(&rx, timeout_ms);
    if (!got) return mp_const_none;
    uint32_t mid = sentai_link_rx_msgid(&rx);
    mp_obj_dict_t *d = mp_obj_new_dict(5);
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_msgid), mp_obj_new_int_from_uint(mid));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_sysid), mp_obj_new_int(sentai_link_rx_sysid(&rx)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_compid), mp_obj_new_int(sentai_link_rx_compid(&rx)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_seq), mp_obj_new_int(sentai_link_rx_seq(&rx)));
    mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_len), mp_obj_new_int(sentai_link_rx_len(&rx)));
    if (mid == 30) {
        // ATTITUDE — time (ms), roll/pitch/yaw (rad), rollspeed/pitchspeed/yawspeed (rad/s)
        uint32_t t; float roll, pitch, yaw, rspd, pspd, yspd;
        sentai_link_rx_attitude(&rx, &t, &roll, &pitch, &yaw, &rspd, &pspd, &yspd);
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_time), mp_obj_new_int_from_uint(t));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_roll), mp_obj_new_float(roll));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_pitch), mp_obj_new_float(pitch));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_yaw), mp_obj_new_float(yaw));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_rollspeed), mp_obj_new_float(rspd));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_pitchspeed), mp_obj_new_float(pspd));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_yawspeed), mp_obj_new_float(yspd));
    } else if (mid == 32) {
        // LOCAL_POSITION_NED — native floats (metres, m/s)
        uint32_t t; float x, y, z, vx, vy, vz;
        sentai_link_rx_local_pos(&rx, &t, &x, &y, &z, &vx, &vy, &vz);
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_time), mp_obj_new_int_from_uint(t));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_x), mp_obj_new_float(x));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_y), mp_obj_new_float(y));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_z), mp_obj_new_float(z));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vx), mp_obj_new_float(vx));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vy), mp_obj_new_float(vy));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vz), mp_obj_new_float(vz));
    } else if (mid == 33) {
        // GLOBAL_POSITION_INT — already integer (degE7, mm, cm/s, cdeg)
        uint32_t t; int32_t lat, lon, alt, rel_alt;
        int16_t vx, vy, vz; uint16_t hdg;
        sentai_link_rx_global_pos(&rx, &t, &lat, &lon, &alt, &rel_alt,
                                  &vx, &vy, &vz, &hdg);
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_time), mp_obj_new_int_from_uint(t));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_lat), mp_obj_new_int(lat));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_lon), mp_obj_new_int(lon));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_alt), mp_obj_new_int(alt));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_rel_alt), mp_obj_new_int(rel_alt));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vx), mp_obj_new_int(vx));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vy), mp_obj_new_int(vy));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_vz), mp_obj_new_int(vz));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_hdg), mp_obj_new_int(hdg));
    } else if (mid == 76) {
        // COMMAND_LONG
        uint8_t tsys, tcomp, conf; uint16_t cmd;
        float p1, p2, p3, p4, p5, p6, p7;
        sentai_link_rx_command_long(&rx, &tsys, &tcomp, &cmd, &conf,
                                    &p1, &p2, &p3, &p4, &p5, &p6, &p7);
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_target_sys), mp_obj_new_int(tsys));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_target_comp), mp_obj_new_int(tcomp));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_command), mp_obj_new_int_from_uint(cmd));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_confirmation), mp_obj_new_int(conf));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p1), mp_obj_new_float(p1));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p2), mp_obj_new_float(p2));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p3), mp_obj_new_float(p3));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p4), mp_obj_new_float(p4));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p5), mp_obj_new_float(p5));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p6), mp_obj_new_float(p6));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_p7), mp_obj_new_float(p7));
    } else if (mid == 253) {
        // STATUSTEXT
        uint8_t severity, chunk_seq; uint16_t id;
        char text[51];
        sentai_link_rx_statustext(&rx, &severity, text, &id, &chunk_seq);
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_severity), mp_obj_new_int(severity));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_text),
                          mp_obj_new_str(text, strlen(text)));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_id), mp_obj_new_int_from_uint(id));
        mp_obj_dict_store(d, MP_OBJ_NEW_QSTR(MP_QSTR_chunk_seq), mp_obj_new_int(chunk_seq));
    }
    return MP_OBJ_FROM_PTR(d);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_receive_obj, 0, 1, mod_sentai_link_receive);

// Optional backend helpers.  SIM implements these for PX4 SITL; ARM may
// leave some of them absent until the transport owns equivalent behavior.
extern void sentai_link_get_stats(uint32_t out[9]) __attribute__((weak));
extern int sentai_link_cmd_arm(int do_arm) __attribute__((weak));
extern int sentai_link_cmd_takeoff(float altitude_m) __attribute__((weak));
extern int sentai_link_cmd_land(void) __attribute__((weak));
extern int sentai_link_send_flow(float dx_rad, float dy_rad, uint32_t dt_us,
                                 uint8_t quality, float distance_m)
    __attribute__((weak));
extern int sentai_link_flow_forward(int enable) __attribute__((weak));
extern int sentai_link_flow_set_distance(float dist_m) __attribute__((weak));

// sentai.link.stats() -> tuple
// (tx_heartbeat, tx_statustext, rx_total, rx_heartbeat, rx_other,
//  rx_parse_err, last_peer_sysid, last_peer_compid, tx_flow)
static mp_obj_t mod_sentai_link_stats(void) {
    uint32_t s[9] = {0};
    if (sentai_link_get_stats) {
        sentai_link_get_stats(s);
    }
    mp_obj_t items[9] = {
        mp_obj_new_int_from_uint(s[0]), mp_obj_new_int_from_uint(s[1]),
        mp_obj_new_int_from_uint(s[2]), mp_obj_new_int_from_uint(s[3]),
        mp_obj_new_int_from_uint(s[4]), mp_obj_new_int_from_uint(s[5]),
        mp_obj_new_int_from_uint(s[6]), mp_obj_new_int_from_uint(s[7]),
        mp_obj_new_int_from_uint(s[8]),
    };
    return mp_obj_new_tuple(9, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_stats_obj,
                                  mod_sentai_link_stats);

static mp_obj_t mod_sentai_link_arm(size_t n_args, const mp_obj_t *args) {
    int do_arm = (n_args > 0) ? mp_obj_get_int(args[0]) : 1;
    return mp_obj_new_int(sentai_link_cmd_arm ?
        sentai_link_cmd_arm(do_arm) : -99);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_arm_obj, 0, 1,
                                            mod_sentai_link_arm);

static mp_obj_t mod_sentai_link_takeoff(size_t n_args,
                                         const mp_obj_t *args) {
    float alt = (n_args > 0) ? mp_obj_get_float(args[0]) : 1.0f;
    return mp_obj_new_int(sentai_link_cmd_takeoff ?
        sentai_link_cmd_takeoff(alt) : -99);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_takeoff_obj, 0, 1,
                                            mod_sentai_link_takeoff);

static mp_obj_t mod_sentai_link_land(void) {
    return mp_obj_new_int(sentai_link_cmd_land ?
        sentai_link_cmd_land() : -99);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_land_obj,
                                  mod_sentai_link_land);

static mp_obj_t mod_sentai_link_send_flow(size_t n_args,
                                           const mp_obj_t *args) {
    float dx = mp_obj_get_float(args[0]);
    float dy = mp_obj_get_float(args[1]);
    uint32_t dt = (uint32_t)mp_obj_get_int(args[2]);
    uint8_t q = (n_args > 3) ? (uint8_t)mp_obj_get_int(args[3]) : 200;
    float dist = (n_args > 4) ? mp_obj_get_float(args[4]) : 1.0f;
    return mp_obj_new_int(sentai_link_send_flow ?
        sentai_link_send_flow(dx, dy, dt, q, dist) : -99);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_send_flow_obj, 3, 5,
                                            mod_sentai_link_send_flow);

// sentai.link.flow(enable[, distance_m]) — enable/disable backend flow
// forwarder when the backend supports it.
static mp_obj_t mod_sentai_link_flow(size_t n_args, const mp_obj_t *args) {
    int en = mp_obj_get_int(args[0]);
    if (n_args > 1 && sentai_link_flow_set_distance) {
        sentai_link_flow_set_distance(mp_obj_get_float(args[1]));
    }
    return mp_obj_new_int(sentai_link_flow_forward ?
        sentai_link_flow_forward(en) : -99);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_flow_obj, 1, 2,
                                            mod_sentai_link_flow);

// --- Build #1885 P0: Native C++ pose cache, RX telemetry filter & non-blocking LinkTxTask ---
typedef struct {
    float x, y, z, vx, vy, vz, roll, pitch, yaw, rel_alt, amsl;
    float home_x, home_y, home_z;
    uint32_t t_ms, disarmed_ms, landed_ms, gcs_rx_ms;
    uint8_t have_lpos, have_att, have_gpos, home_set;
} mp_sentai_link_pose_t;

extern int  sentai_link_get_pose(mp_sentai_link_pose_t* out);
extern int  sentai_link_is_hil(void);
extern int  sentai_link_get_rates(uint32_t* out7) __attribute__((weak));
extern void sentai_link_get_wire(uint32_t* out3) __attribute__((weak));
extern void sentai_link_anchor_home(void);
extern void sentai_link_set_rx_filter(int enable);
extern int  sentai_link_tx_start(int auto_hb_type);
extern int  sentai_link_tx_stop(void);
extern int  sentai_link_say_async(const char* text, uint8_t severity, int rep);
extern void sentai_link_set_map_stream(int enable);
extern int  sentai_link_trigger_map_dump(void);
extern void sentai_link_set_obs_stream(int mode, uint16_t cm, int dur_s);

// sentai.link.pose() -> (valid, x, y, z, vx, vy, vz, roll, pitch, yaw, rel_alt, amsl, agl,
//                        hx, hy, hz, home_set, disarmed_ms, landed_ms, gcs_rx_ms)
// sentai.link.pose(1) -> (arming_allowed, att_hz, lpos_hz, gpos_hz, att_age_ms, lpos_age_ms, gpos_age_ms, requests)
static mp_obj_t mod_sentai_link_pose(size_t n_args, const mp_obj_t *args) {
    if (n_args > 0 && mp_obj_get_int(args[0]) == 1) {
        uint32_t r[7] = {0, 0, 0, 0, 0, 0, 0};
        const int ok = sentai_link_get_rates ? sentai_link_get_rates(r) : 0;
        mp_obj_t rt[8] = {
            mp_obj_new_int(ok),
            mp_obj_new_float((float)r[0] / 10.0f), mp_obj_new_float((float)r[1] / 10.0f),
            mp_obj_new_float((float)r[2] / 10.0f),
            mp_obj_new_int_from_uint(r[3]), mp_obj_new_int_from_uint(r[4]), mp_obj_new_int_from_uint(r[5]),
            mp_obj_new_int_from_uint(r[6]),
        };
        return mp_obj_new_tuple(8, rt);
    }
    // sentai.link.pose(2) -> (px4_frames_decoded, px4_frames_lost, uart_bytes)
    if (n_args > 0 && mp_obj_get_int(args[0]) == 2) {
        uint32_t w[3] = {0, 0, 0};
        if (sentai_link_get_wire) sentai_link_get_wire(w);
        mp_obj_t wt[3] = { mp_obj_new_int_from_uint(w[0]), mp_obj_new_int_from_uint(w[1]), mp_obj_new_int_from_uint(w[2]) };
        return mp_obj_new_tuple(3, wt);
    }
    mp_sentai_link_pose_t p;
    memset(&p, 0, sizeof(p));
    int ok = sentai_link_get_pose(&p);
    float agl = p.home_set ? -(p.z - p.home_z) : p.rel_alt;
    mp_obj_t tup[20] = {
        mp_obj_new_int(ok),
        mp_obj_new_float(p.x), mp_obj_new_float(p.y), mp_obj_new_float(p.z),
        mp_obj_new_float(p.vx), mp_obj_new_float(p.vy), mp_obj_new_float(p.vz),
        mp_obj_new_float(p.roll), mp_obj_new_float(p.pitch), mp_obj_new_float(p.yaw),
        mp_obj_new_float(p.rel_alt), mp_obj_new_float(p.amsl), mp_obj_new_float(agl),
        mp_obj_new_float(p.home_x), mp_obj_new_float(p.home_y), mp_obj_new_float(p.home_z),
        mp_obj_new_int(p.home_set),
        mp_obj_new_int_from_uint(p.disarmed_ms),
        mp_obj_new_int_from_uint(p.landed_ms),
        mp_obj_new_int_from_uint(p.gcs_rx_ms),
    };
    return mp_obj_new_tuple(20, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_pose_obj, 0, 1, mod_sentai_link_pose);

static mp_obj_t mod_sentai_link_anchor_home(void) {
    sentai_link_anchor_home();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_anchor_home_obj, mod_sentai_link_anchor_home);

static mp_obj_t mod_sentai_link_rx_filter(mp_obj_t en_obj) {
    sentai_link_set_rx_filter(mp_obj_get_int(en_obj));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_link_rx_filter_obj, mod_sentai_link_rx_filter);

static mp_obj_t mod_sentai_link_tx_start(size_t n_args, const mp_obj_t *args) {
    int hb = (n_args >= 1) ? mp_obj_get_int(args[0]) : 18;
    return mp_obj_new_int(sentai_link_tx_start(hb));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_tx_start_obj, 0, 1, mod_sentai_link_tx_start);

static mp_obj_t mod_sentai_link_tx_stop(void) {
    return mp_obj_new_int(sentai_link_tx_stop());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_tx_stop_obj, mod_sentai_link_tx_stop);

// sentai.link.say(text[, severity=6, rep=1]) -> 0 (NON-BLOCKING async queue!)
static mp_obj_t mod_sentai_link_say(size_t n_args, const mp_obj_t *args) {
    const char *txt = mp_obj_str_get_str(args[0]);
    uint8_t sev = (n_args >= 2) ? (uint8_t)mp_obj_get_int(args[1]) : 6;
    int rep = (n_args >= 3) ? mp_obj_get_int(args[2]) : 1;
    return mp_obj_new_int(sentai_link_say_async(txt, sev, rep));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_say_obj, 1, 3, mod_sentai_link_say);

static mp_obj_t mod_sentai_link_map_stream(mp_obj_t en_obj) {
    sentai_link_set_map_stream(mp_obj_get_int(en_obj));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_sentai_link_map_stream_obj, mod_sentai_link_map_stream);

static mp_obj_t mod_sentai_link_map_dump(void) {
    return mp_obj_new_int(sentai_link_trigger_map_dump());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_map_dump_obj, mod_sentai_link_map_dump);

static mp_obj_t mod_sentai_link_obs_stream(size_t n_args, const mp_obj_t *args) {
    int mode = mp_obj_get_int(args[0]);
    uint16_t cm = (n_args >= 2) ? (uint16_t)mp_obj_get_int(args[1]) : 120;
    int dur_s = (n_args >= 3) ? mp_obj_get_int(args[2]) : 0;
    sentai_link_set_obs_stream(mode, cm, dur_s);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_sentai_link_obs_stream_obj, 1, 3, mod_sentai_link_obs_stream);

// sentai.link.is_hil() -> True (PX4 HIL), False (real flight), or None (no PX4 heartbeat yet)
static mp_obj_t mod_sentai_link_is_hil(void) {
    int v = sentai_link_is_hil();
    if (v < 0) return mp_const_none;
    return mp_obj_new_bool(v != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_sentai_link_is_hil_obj, mod_sentai_link_is_hil);

// ---- module table ----
static const mp_rom_map_elem_t sentai_link_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),          MP_ROM_QSTR(MP_QSTR_link) },
    { MP_ROM_QSTR(MP_QSTR_init),              MP_ROM_PTR(&mod_sentai_link_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),              MP_ROM_PTR(&mod_sentai_link_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_debug),             MP_ROM_PTR(&mod_sentai_link_debug_obj) },
    { MP_ROM_QSTR(MP_QSTR_heartbeat),         MP_ROM_PTR(&mod_sentai_link_heartbeat_obj) },
    { MP_ROM_QSTR(MP_QSTR_send),              MP_ROM_PTR(&mod_sentai_link_send_obj) },
    { MP_ROM_QSTR(MP_QSTR_say),               MP_ROM_PTR(&mod_sentai_link_say_obj) },
    { MP_ROM_QSTR(MP_QSTR_pose),              MP_ROM_PTR(&mod_sentai_link_pose_obj) },
    { MP_ROM_QSTR(MP_QSTR_anchor_home),       MP_ROM_PTR(&mod_sentai_link_anchor_home_obj) },
    { MP_ROM_QSTR(MP_QSTR_rx_filter),         MP_ROM_PTR(&mod_sentai_link_rx_filter_obj) },
    { MP_ROM_QSTR(MP_QSTR_tx_start),          MP_ROM_PTR(&mod_sentai_link_tx_start_obj) },
    { MP_ROM_QSTR(MP_QSTR_tx_stop),           MP_ROM_PTR(&mod_sentai_link_tx_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_map_stream),        MP_ROM_PTR(&mod_sentai_link_map_stream_obj) },
    { MP_ROM_QSTR(MP_QSTR_map_dump),          MP_ROM_PTR(&mod_sentai_link_map_dump_obj) },
    { MP_ROM_QSTR(MP_QSTR_obs_stream),        MP_ROM_PTR(&mod_sentai_link_obs_stream_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_detection),    MP_ROM_PTR(&mod_sentai_link_send_detection_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_update),       MP_ROM_PTR(&mod_sentai_link_send_update_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_delete),       MP_ROM_PTR(&mod_sentai_link_send_delete_obj) },
    { MP_ROM_QSTR(MP_QSTR_command),           MP_ROM_PTR(&mod_sentai_link_command_obj) },
    { MP_ROM_QSTR(MP_QSTR_obstacle_distance), MP_ROM_PTR(&mod_sentai_link_obstacle_distance_obj) },
    { MP_ROM_QSTR(MP_QSTR_obstacles_from_tracker), MP_ROM_PTR(&mod_sentai_link_obstacles_from_tracker_obj) },
    { MP_ROM_QSTR(MP_QSTR_obstacles_from_points), MP_ROM_PTR(&mod_sentai_link_obstacles_from_points_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_position_target), MP_ROM_PTR(&mod_sentai_link_set_position_target_obj) },
    { MP_ROM_QSTR(MP_QSTR_available),         MP_ROM_PTR(&mod_sentai_link_available_obj) },
    { MP_ROM_QSTR(MP_QSTR_receive),           MP_ROM_PTR(&mod_sentai_link_receive_obj) },
    { MP_ROM_QSTR(MP_QSTR_stats),             MP_ROM_PTR(&mod_sentai_link_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_arm),               MP_ROM_PTR(&mod_sentai_link_arm_obj) },
    { MP_ROM_QSTR(MP_QSTR_takeoff),           MP_ROM_PTR(&mod_sentai_link_takeoff_obj) },
    { MP_ROM_QSTR(MP_QSTR_land),              MP_ROM_PTR(&mod_sentai_link_land_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_flow),         MP_ROM_PTR(&mod_sentai_link_send_flow_obj) },
    { MP_ROM_QSTR(MP_QSTR_flow),              MP_ROM_PTR(&mod_sentai_link_flow_obj) },
    { MP_ROM_QSTR(MP_QSTR_is_hil),            MP_ROM_PTR(&mod_sentai_link_is_hil_obj) },
};
static MP_DEFINE_CONST_DICT(sentai_link_globals, sentai_link_globals_table);
static const mp_obj_module_t sentai_link_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&sentai_link_globals,
};
