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

#ifdef __cplusplus
}
#endif

#endif  // SENTAI_LINK_H_
