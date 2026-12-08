// MAVLink v2 bridge for SentAI
// Communicates with a MAVLink-capable autopilot / GCS over UART.
//
// Uses the official MAVLink C library (c_library_v2) from third_party/mavlink/.
// All message types and CRC_EXTRA values come from the library headers.
//
// TX: VisionMessage encoded as base64 in chunked STATUSTEXT messages.
// TX: HEARTBEAT, COMMAND_LONG, raw STATUSTEXT.
// RX: All common MAVLink messages decoded via the official library.
//
// Architecture:
//   - Dedicated FreeRTOS RX task reads UART, feeds mavlink_parse_char()
//   - Decoded messages are queued in a FreeRTOS queue as link_rx_msg_t
//   - TX is synchronous: pack with mavlink_msg_*_pack(), serialize with
//     mavlink_msg_to_send_buffer(), send over UART (mutex-protected)
//   - Uses existing sentai_uart_serial_* bridge (LPUART6 via ConsoleM7)
//   - UART cannot be shared with sentai.mesh — only one at a time

#ifndef SENTAI_LINK_H_
#define SENTAI_LINK_H_

#include <stdint.h>

// Include official MAVLink common dialect (defines all msg types, enums, CRCs)
#include <common/mavlink.h>

#ifdef __cplusplus
extern "C" {
#endif

// ===================== Queue config =====================
#define LINK_RX_QUEUE_DEPTH     16

// ===================== Received message wrapper =====================
// Wraps a mavlink_message_t with convenience fields for MicroPython.
// The full decoded payload is accessible via mavlink_msg_*_decode().
typedef struct {
    mavlink_message_t msg;    // official MAVLink message (contains msgid, sysid, compid, seq, payload)
} link_rx_msg_t;

// ===================== Public API =====================

// Initialize MAVLink bridge: opens UART, starts RX task.
// baudrate: typically 57600 or 115200 for MAVLink telemetry.
// sysid/compid: our MAVLink system/component ID (default 1/191 = onboard computer).
// Returns 0 on success, negative on error.
int sentai_link_init(uint32_t baudrate, uint8_t sysid, uint8_t compid);

// Stop MAVLink bridge: stops RX task, closes UART.
int sentai_link_stop(void);

// Check if MAVLink bridge is running.
int sentai_link_is_running(void);

// Set debug level: 0=off, 1=TX/RX summary, 2=+hex dump
void sentai_link_set_debug(int level);

// Check how many received MAVLink messages are queued.
int sentai_link_available(void);

// Receive the next MAVLink message (non-blocking). Returns 1 if got one.
int sentai_link_receive(link_rx_msg_t* msg);

// Receive with timeout (ms). <=0=poll (non-blocking), >0=wait up to N ms (clamped to 60s).
int sentai_link_receive_wait(link_rx_msg_t* msg, int timeout_ms);

// Send a HEARTBEAT message.
// type: MAV_TYPE (e.g. 6=GCS, 18=onboard_controller)
int sentai_link_send_heartbeat(uint8_t type);

// Send a STATUSTEXT message (single, max 50 chars).
// severity: MAV_SEVERITY (0-7)
int sentai_link_send_statustext(uint8_t severity, const char* text);

// Send a VisionMessage as base64-encoded STATUSTEXT chunks.
// The VisionMessage is nanopb-encoded, base64-encoded, then split into
// multiple STATUSTEXT messages using id + chunk_seq for reassembly.
// severity: MAV_SEVERITY for the STATUSTEXT wrapper.
// Ground coords: gx_cm/gy_cm (East/North from camera), width_cm.
int sentai_link_send_vision(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t class_id,
    int32_t gx_cm, int32_t gy_cm, int16_t width_cm,
    uint8_t severity);

// Send a VisionMessage (UpdateDetection) as base64 STATUSTEXT chunks.
// Ground coords: gx_cm/gy_cm.
int sentai_link_send_vision_update(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t age,
    int32_t gx_cm, int32_t gy_cm,
    uint8_t severity);

// Send a VisionMessage (DeleteDetection) as base64 STATUSTEXT chunks.
// reason: TRACK_EVT_LOST (3) or TRACK_EVT_REMOVED (4).
int sentai_link_send_vision_delete(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint32_t reason, uint32_t age, uint32_t total_hits,
    int32_t last_gx_cm, int32_t last_gy_cm,
    uint8_t severity);

// Send raw COMMAND_LONG message.
// param1..7 are native float values (sent directly on wire).
int sentai_link_send_command_long(
    uint8_t target_sys, uint8_t target_comp,
    uint16_t command, uint8_t confirmation,
    float param1, float param2, float param3, float param4,
    float param5, float param6, float param7);

// Send MAVLink OBSTACLE_DISTANCE (msgid 330).
// distances_cm must have exactly 72 entries (cm units).
int sentai_link_send_obstacle_distance(
    const uint16_t* distances_cm,
    uint8_t increment_deg,
    uint16_t min_distance_cm,
    uint16_t max_distance_cm,
    float increment_f_deg,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame);

// Build and send OBSTACLE_DISTANCE from current tracker tracks.
// Uses tracker ground coordinates (gx_cm/gy_cm/dist_cm/width_cm), taking
// camera mount orientation from tracker camera_config()/set_pose().
int sentai_link_send_obstacles_from_tracker(
    uint16_t max_distance_cm,
    uint16_t min_distance_cm,
    float horizontal_fov_deg,
    uint8_t increment_deg,
    uint8_t include_lost,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame);

// Build and send OBSTACLE_DISTANCE from arbitrary 2D obstacle points.
// points_xy_cm: flat array [x_cm0, y_cm0, x_cm1, y_cm1, ...]
// radii_cm: optional radius per point (may be NULL).
int sentai_link_send_obstacles_from_points(
    const int32_t* points_xy_cm,
    const uint16_t* radii_cm,
    int count,
    uint16_t max_distance_cm,
    uint16_t min_distance_cm,
    uint8_t increment_deg,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame);

// Send MAVLink SET_POSITION_TARGET_LOCAL_NED (msgid 84).
// time_boot_ms is populated from GPT1 ms; afx=afy=afz=0.0f.
int sentai_link_send_position_target_local_ned(
    uint8_t target_sys, uint8_t target_comp,
    uint8_t coord_frame, uint16_t type_mask,
    float x, float y, float z,
    float vx, float vy, float vz,
    float yaw, float yaw_rate);

// Decode helpers for opaque link_rx_msg_t
void sentai_link_rx_statustext(
    const link_rx_msg_t* m,
    uint8_t* severity,
    char text_out[51],
    uint16_t* id,
    uint8_t* chunk_seq);

void sentai_link_rx_command_long(
    const link_rx_msg_t* m,
    uint8_t* target_sys, uint8_t* target_comp,
    uint16_t* command, uint8_t* confirmation,
    float* p1, float* p2, float* p3, float* p4,
    float* p5, float* p6, float* p7);

void sentai_link_rx_attitude(
    const link_rx_msg_t* m,
    uint32_t* time_boot_ms,
    float* roll, float* pitch, float* yaw,
    float* rollspeed, float* pitchspeed, float* yawspeed);

// Cached latest PX4 vehicle pose updated directly in C++ link_rx_task (zero MicroPython overhead).
typedef struct {
    float x, y, z;          // LOCAL_POSITION_NED (m)
    float vx, vy, vz;       // velocity (m/s)
    float roll, pitch, yaw; // ATTITUDE (rad)
    float rel_alt;          // GLOBAL_POSITION_INT relative_alt (m)
    float amsl;             // GLOBAL_POSITION_INT alt AMSL (m)
    float home_x, home_y;   // anchored home X, Y in LOCAL_POSITION_NED
    float home_z;           // anchored ground Z in LOCAL_POSITION_NED
    uint32_t t_ms;          // FreeRTOS tick ms of last local_pos update
    uint32_t disarmed_ms;   // tick ms when PX4 emitted "disarm"
    uint32_t landed_ms;     // tick ms when PX4 emitted "landing detected"
    uint32_t gcs_rx_ms;     // tick ms of last packet from sysid==255 (GCS)
    uint8_t have_lpos;
    uint8_t have_att;
    uint8_t have_gpos;
    uint8_t home_set;
} sentai_link_pose_t;

// EXP-s288 pose stream rates.  out7: rate x10 of ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, then the
// age (ms) of the newest message of each, then the number of request rounds sent to PX4.
// Returns 1 when the streams are fast and fresh enough for arming (see kRateMinHz in sentai_link.cc).
// sentai_link_send_command_long() returns -6 for ARM / TAKEOFF while this is 0.
int sentai_link_get_rates(uint32_t* out7);
// out3: PX4 frames decoded, PX4 frames lost on the wire (sequence gaps), bytes read from the UART.
void sentai_link_get_wire(uint32_t* out3);

// Thread-safe snapshot of latest PX4 pose (returns 1 if have_lpos && have_att, else 0).
int sentai_link_get_pose(sentai_link_pose_t* out);

// Auto-detected PX4 flight mode from MAVLink HEARTBEAT.base_mode:
//   1 = HIL simulation (MAV_MODE_FLAG_HIL_ENABLED set), 0 = real flight, -1 = no PX4 heartbeat yet.
int sentai_link_is_hil(void);

// Re-anchor ground home (x, y, z) from current local_pos + rel_alt (called at takeoff).
void sentai_link_anchor_home(void);

// Enable/disable dropping high-rate PX4 telemetry (msgids 30/32/33) from Python RX queue
// after s_px4_pose is updated in C++ (prevents 16-slot queue overflow & ABORT drops!).
void sentai_link_set_rx_filter(int enable);

// ===================== Non-blocking LinkTxTask (sentai_link_tx_task.cc) =====================
int  sentai_link_tx_start(int auto_hb_type);
int  sentai_link_tx_stop(void);
int  sentai_link_tx_running(void);
int  sentai_link_say_async(const char* text, uint8_t severity, int rep);
void sentai_link_set_map_stream(int enable);
int  sentai_link_trigger_map_dump(void);
void sentai_link_set_obs_stream(int mode, uint16_t cm, int dur_s);

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_LINK_H_
