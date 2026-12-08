/*
 * sentai_mavlink_udp_bridge.cc — SIM-only MAVLink-over-UDP bridge (replaces the ARM
 * sentai_link.cc which depends on tracker/mesh/health/nanopb).
 *
 * Implements the SAME public C ABI as sentai_link.cc so that
 * modsentai_link.c (the MicroPython binding) and any `sentai.link.*`
 * call work unchanged in SIM.
 *
 * Transport: sentai_uart_serial_udp.c (UDP datagram pipe to PX4 SITL
 * MAVLink endpoint, default 127.0.0.1:14540).
 *
 * Phase 6 scope:
 *   - init / stop / debug-level
 *   - send_heartbeat (MAV_TYPE_ONBOARD_CONTROLLER by default)
 *   - send_statustext (severity + text)
 *   - background reader task: parses incoming heartbeats, counts them
 *     in g_link_stats, exposed via sentai.link.stats() for the ping test
 *
 * Future:
 *   - send_tunnel(payload_type, data, len) for REPL-over-MAVLink
 *   - rx callback hook so REPL bytes coming back can be fed into the
 *     MicroPython stdin queue
 *
 * NASA/JPL discipline:
 *   - All loops bounded (reader has bounded recv + sleep, no busy-wait)
 *   - All allocations static (no malloc per packet)
 *   - All returns checked
 *   - Reader task has a stop flag + bounded join
 */
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <atomic>

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"

extern "C" {
/* UART backend (sim/sentai_uart_serial_udp.c + sentai_platform_sim_backend.c) */
extern int  sentai_uart_claim(int owner);
extern void sentai_uart_release(int owner);
extern int  sentai_uart_serial_open(void);
extern void sentai_uart_serial_close(void);
extern int  sentai_uart_serial_is_open(void);
extern int  sentai_uart_serial_write(const uint8_t* buf, int size);
extern int  sentai_uart_serial_read(uint8_t* buf, int max_size, int timeout_ms);
extern void sentai_uart_set_baudrate(uint32_t baudrate);
extern void sentai_uart_restore_baudrate(void);
}

/* Pull in MAVLink common dialect (header-only, same as ARM build).
 * NOTE: MAVLINK_USE_CONVENIENCE_FUNCTIONS is checked via #ifdef, so it
 * must NOT be defined here.  We use mavlink_*_pack + mavlink_msg_to_send_buffer
 * which are the non-convenience APIs (no comm_send_ch dependency). */
#define MAVLINK_NO_CONVERSION_HELPERS
#define MAVLINK_NO_SIGNATURE_CHECK
#include <common/mavlink.h>


/* ---- REPL-over-MAVLink TUNNEL bridge (Sim.md §10m.b) ---------------------
 *
 * Host (pymavlink) → sentai_sim REPL:
 *   sender wraps a REPL command in a MAVLink TUNNEL message with
 *   payload_type = SENTAI_REPL_PAYLOAD (0xC0DE, in the >32767 "local
 *   experimental" block).  Reader task below detects it and pushes
 *   bytes into the FIFO.  main_sim.c::sim_read_line() drains the FIFO
 *   alongside actual stdin, so MicroPython sees radio bytes as if they
 *   were typed locally.
 *
 * Bounded: 4 KB ring (~32 command lines), drop-on-overflow with a
 * dropped-byte counter (no infinite buffering).  Single producer
 * (reader task), single consumer (main REPL task) → lock-free SPSC
 * with std::atomic indices.
 */
#define SENTAI_REPL_PAYLOAD     0xC0DE
#define REPL_FIFO_SZ            4096

static char         s_repl_fifo[REPL_FIFO_SZ];
static std::atomic<uint32_t> s_repl_w{0};
static std::atomic<uint32_t> s_repl_r{0};
static std::atomic<uint32_t> s_repl_dropped{0};


/* ---- Pose cache (PX4 → sentai.servo, Task #47) -----------------------
 * Single writer (link_reader_task), single reader (MP task via
 * sentai_link_pose()).  Atomic seq publishes new snapshots; readers
 * sample seq before/after read to detect tearing (4 floats > 1 word).
 *
 * Coordinates: PX4 LOCAL_POSITION_NED is North-East-Down.  We translate
 * to ENU (East-North-Up) so the mission API stays consistent with cf2
 * (which is ENU in stateEstimate).  yaw comes from ATTITUDE.yaw, range
 * [-π,π], radians — matches cf2 stabilizer.yaw convention close enough
 * for thesis-grade mission code (operator chose servo.pose() as
 * "best-effort backend-uniform pose", not metric guarantee).
 */
static std::atomic<uint32_t> s_link_pose_seq{0};
static std::atomic<uint32_t> s_link_pose_ready{0};
static float                 s_link_pose_x   = 0.0f;
static float                 s_link_pose_y   = 0.0f;
static float                 s_link_pose_z   = 0.0f;
static float                 s_link_pose_yaw = 0.0f;

/* Cached PX4 vehicle pose matching examples/sentai_runtime/sentai_link.h
 * (sentai_link_pose_t) and bindings/modsentai_link.c (mp_sentai_link_pose_t). */
typedef struct {
    float x, y, z;
    float vx, vy, vz;
    float roll, pitch, yaw;
    float rel_alt;
    float amsl;
    float home_x, home_y;
    float home_z;
    uint32_t t_ms;
    uint32_t disarmed_ms;
    uint32_t landed_ms;
    uint32_t gcs_rx_ms;
    uint8_t have_lpos;
    uint8_t have_att;
    uint8_t have_gpos;
    uint8_t home_set;
} sentai_link_pose_t;

static sentai_link_pose_t    s_px4_pose{};
static std::atomic<int>      s_rx_filter_telem{0};

/* Seqlock pattern (embeded.md §3.4):
 *   Writer: seq++ → odd ("in-flight"), write fields, seq++ → even.
 *   Reader: load seq.  If odd, retry.  Else read fields, load seq
 *           again — equal = consistent snapshot.
 * Single writer (link_reader_task), single reader (MP task).  Bounded
 * retry (4 attempts) so reader can't spin forever on a stuck writer. */
static inline void link_pose_publish(float x, float y, float z, float yaw) {
    s_link_pose_seq.fetch_add(1, std::memory_order_release);  /* → odd */
    s_link_pose_x   = x;
    s_link_pose_y   = y;
    s_link_pose_z   = z;
    s_link_pose_yaw = yaw;
    s_link_pose_seq.fetch_add(1, std::memory_order_release);  /* → even */
    s_link_pose_ready.store(1, std::memory_order_release);
}

extern "C" int sentai_link_pose(float* x, float* y, float* z, float* yaw) {
    if (s_link_pose_ready.load(std::memory_order_acquire) == 0) return -2;
    for (int retry = 0; retry < 4; retry++) {
        uint32_t s0 = s_link_pose_seq.load(std::memory_order_acquire);
        if (s0 & 1u) continue;   /* writer in-flight, retry */
        float vx = s_link_pose_x;
        float vy = s_link_pose_y;
        float vz = s_link_pose_z;
        float vyaw = s_link_pose_yaw;
        uint32_t s1 = s_link_pose_seq.load(std::memory_order_acquire);
        if (s0 == s1) {
            if (x)   *x   = vx;
            if (y)   *y   = vy;
            if (z)   *z   = vz;
            if (yaw) *yaw = vyaw;
            return 0;
        }
    }
    return -2;
}

extern "C" int sentai_link_pose_subscribe(int period_ms) {
    /* PX4 streams LOCAL_POSITION_NED + ATTITUDE by default once the EKF
     * publishes a local frame.  No subscribe handshake is needed —
     * unlike cf2 LOG TOC, the reader task just picks them up.  We could
     * issue REQUEST_DATA_STREAM here to bump rate, but that's a v1.14-
     * deprecated MAVLink message; leaving streams at PX4 defaults
     * (LOCAL_POSITION_NED ~50 Hz, ATTITUDE ~50 Hz) which match the
     * mission needs (≤10 Hz pose poll). */
    (void)period_ms;
    return 0;
}

static void repl_fifo_push(const uint8_t* src, size_t n) {
    /* Bounded loop: at most `n` iterations, each O(1). */
    for (size_t i = 0; i < n; ++i) {
        uint32_t w = s_repl_w.load(std::memory_order_relaxed);
        uint32_t nw = (w + 1) % REPL_FIFO_SZ;
        if (nw == s_repl_r.load(std::memory_order_acquire)) {
            /* Full — drop and count.  Better than blocking on a fifo
             * the consumer might not be draining (consumer = main MP
             * task which can be busy in an exec).  */
            s_repl_dropped.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        s_repl_fifo[w] = (char)src[i];
        s_repl_w.store(nw, std::memory_order_release);
    }
}


extern "C" int sentai_link_repl_rx_pop(char* out, int max_n) {
    if (!out || max_n <= 0) return 0;
    int popped = 0;
    while (popped < max_n) {
        uint32_t r = s_repl_r.load(std::memory_order_relaxed);
        if (r == s_repl_w.load(std::memory_order_acquire)) break;
        out[popped++] = s_repl_fifo[r];
        s_repl_r.store((r + 1) % REPL_FIFO_SZ, std::memory_order_release);
    }
    return popped;
}


extern "C" int sentai_link_send_tunnel(uint16_t payload_type,
                                         const uint8_t* data, int len,
                                         uint8_t target_sys,
                                         uint8_t target_comp) {
    if (!data || len <= 0) return 0;
    if (len > 128) len = 128;
    /* Static payload buffer to avoid memcpy from caller into stack. */
    uint8_t payload[128];
    memset(payload, 0, sizeof payload);
    memcpy(payload, data, (size_t)len);
    mavlink_message_t msg;
    extern uint8_t s_sysid_get(void);   /* fwd decl below */
    extern uint8_t s_compid_get(void);
    mavlink_msg_tunnel_pack(s_sysid_get(), s_compid_get(), &msg,
        target_sys, target_comp, payload_type, (uint8_t)len, payload);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    int wlen = mavlink_msg_to_send_buffer(wire, &msg);
    return sentai_uart_serial_write(wire, wlen);
}


/* ---- Module state ---- */
struct LinkStats {
    std::atomic<uint32_t> tx_heartbeat{0};
    std::atomic<uint32_t> tx_statustext{0};
    std::atomic<uint32_t> tx_flow{0};
    std::atomic<uint32_t> rx_total{0};
    std::atomic<uint32_t> rx_heartbeat{0};
    std::atomic<uint32_t> rx_other{0};
    std::atomic<uint32_t> rx_parse_err{0};
    std::atomic<uint32_t> last_peer_sysid{0};
    std::atomic<uint32_t> last_peer_compid{0};
};
static LinkStats          s_stats;
static uint8_t            s_sysid  = 1;
static uint8_t            s_compid = 191;   /* MAV_COMP_ID_ONBOARD_COMPUTER */
static int                s_debug_level = 0;
static TaskHandle_t       s_reader_task = nullptr;
static std::atomic<bool>  s_reader_stop{false};
static std::atomic<bool>  s_open{false};

/* ---- Flow forwarder state (C-side, Python is on/off only) ---- */
static TaskHandle_t       s_fwd_task = nullptr;
static std::atomic<bool>  s_fwd_run{false};
static float              s_fwd_distance_m = 1.0f;

/* ---- Heartbeat broadcaster state ---- */
static TaskHandle_t       s_hb_task = nullptr;
static std::atomic<bool>  s_hb_run{false};

/* Accessors used by extern "C" send_tunnel above. */
extern "C" uint8_t s_sysid_get(void)  { return s_sysid; }
extern "C" uint8_t s_compid_get(void) { return s_compid; }


/* ---- Reader task: parses MAVLink frames coming back from PX4 ---- */
static void link_reader_task(void* arg) {
    (void)arg;
    uint8_t rxbuf[512];
    fprintf(stderr, "sentai.link: reader task started (s_sock=open=%d)\r\n",
            sentai_uart_serial_is_open());
    while (!s_reader_stop.load()) {
        int n = sentai_uart_serial_read(rxbuf, sizeof rxbuf, 0);     /* non-blocking */
        if (n <= 0) {
            /* Yield via FreeRTOS delay so POSIX SIGALRM/EINTR never starves REPL. */
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        s_stats.rx_total.fetch_add((uint32_t)n);
        /* Feed bytes through MAVLink parser, channel 0. */
        mavlink_message_t msg;
        mavlink_status_t  st = {};
        for (int i = 0; i < n; ++i) {
            st.parse_error = 0;
            if (mavlink_parse_char(MAVLINK_COMM_0, rxbuf[i], &msg, &st)) {
                const uint32_t now_ms =
                    (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
                if (msg.sysid == 255u) {
                    taskENTER_CRITICAL();
                    s_px4_pose.gcs_rx_ms = now_ms;
                    taskEXIT_CRITICAL();
                }
                if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    s_stats.rx_heartbeat.fetch_add(1);
                    s_stats.last_peer_sysid.store(msg.sysid);
                    s_stats.last_peer_compid.store(msg.compid);
                    if (s_debug_level >= 1) {
                        fprintf(stderr, "[link.rx] HEARTBEAT sys=%u comp=%u "
                                        "(tot=%u)\r\n",
                                msg.sysid, msg.compid,
                                s_stats.rx_heartbeat.load());
                    }
                } else if (msg.msgid == MAVLINK_MSG_ID_TUNNEL) {
                    mavlink_tunnel_t t;
                    mavlink_msg_tunnel_decode(&msg, &t);
                    if (t.payload_type == SENTAI_REPL_PAYLOAD) {
                        /* Target check: 0 = broadcast, our sysid = direct. */
                        if (t.target_system == 0 || t.target_system == s_sysid) {
                            uint8_t len = t.payload_length;
                            if (len > 128) len = 128;
                            /* Crazyflie-radio convention: only lines that
                             * start with '$' are executed (matches
                             * `$exec` pattern from
                             * feedback_radio_no_file_transfer.md memory).
                             * Strip the '$' before pushing so the REPL
                             * sees clean Python.  Lines without '$' are
                             * dropped silently — stray bytes won't run. */
                            const uint8_t* p = t.payload;
                            int n = (int)len;
                            if (n > 0 && p[0] == '$') {
                                /* Accept three forms (Crazyflie-radio
                                 * `$exec` convention):
                                 *   `$cmd`        → strip '$'
                                 *   `$ cmd`       → strip '$ '
                                 *   `$exec cmd`   → strip '$exec '
                                 */
                                p++; n--;
                                if (n >= 5 && memcmp(p, "exec ", 5) == 0) {
                                    p += 5; n -= 5;
                                } else if (n > 0 && p[0] == ' ') {
                                    p++; n--;
                                }
                                repl_fifo_push(p, (size_t)n);
                                if (s_debug_level >= 1) {
                                    fprintf(stderr, "[link.rx] REPL TUNNEL "
                                                    "%d bytes (after $-strip) "
                                                    "from sys=%u\r\n",
                                            n, msg.sysid);
                                }
                            } else {
                                if (s_debug_level >= 1) {
                                    fprintf(stderr, "[link.rx] TUNNEL %u "
                                                    "bytes DROPPED (no $ "
                                                    "marker)\r\n", len);
                                }
                            }
                        }
                    } else {
                        s_stats.rx_other.fetch_add(1);
                    }
                } else if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                    // PX4 → SentAI pose feed (Task #47).
                    // LOCAL_POSITION_NED is NED → translate to ENU
                    // (x_east = y_NED, y_north = x_NED, z_up = -z_NED).
                    mavlink_local_position_ned_t lp;
                    mavlink_msg_local_position_ned_decode(&msg, &lp);
                    float x_enu = lp.y;
                    float y_enu = lp.x;
                    float z_up  = -lp.z;
                    // Keep the previous yaw — ATTITUDE handler below refreshes it.
                    link_pose_publish(x_enu, y_enu, z_up, s_link_pose_yaw);
                    taskENTER_CRITICAL();
                    s_px4_pose.x = lp.x;
                    s_px4_pose.y = lp.y;
                    s_px4_pose.z = lp.z;
                    s_px4_pose.vx = lp.vx;
                    s_px4_pose.vy = lp.vy;
                    s_px4_pose.vz = lp.vz;
                    s_px4_pose.t_ms = now_ms;
                    s_px4_pose.have_lpos = 1u;
                    taskEXIT_CRITICAL();
                } else if (msg.msgid == MAVLINK_MSG_ID_ATTITUDE) {
                    mavlink_attitude_t at;
                    mavlink_msg_attitude_decode(&msg, &at);
                    link_pose_publish(s_link_pose_x, s_link_pose_y,
                                       s_link_pose_z, at.yaw);
                    taskENTER_CRITICAL();
                    s_px4_pose.roll = at.roll;
                    s_px4_pose.pitch = at.pitch;
                    s_px4_pose.yaw = at.yaw;
                    s_px4_pose.have_att = 1u;
                    taskEXIT_CRITICAL();
                } else if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
                    mavlink_global_position_int_t gp;
                    mavlink_msg_global_position_int_decode(&msg, &gp);
                    taskENTER_CRITICAL();
                    s_px4_pose.rel_alt = (float)gp.relative_alt * 0.001f;
                    s_px4_pose.amsl = (float)gp.alt * 0.001f;
                    s_px4_pose.have_gpos = 1u;
                    taskEXIT_CRITICAL();
                } else {
                    s_stats.rx_other.fetch_add(1);
                    if (s_debug_level >= 2) {
                        fprintf(stderr, "[link.rx] msgid=%u sys=%u comp=%u\r\n",
                                msg.msgid, msg.sysid, msg.compid);
                    }
                }
            }
            if (st.parse_error) {
                s_stats.rx_parse_err.fetch_add(1);
            }
        }
    }
    s_reader_task = nullptr;
    vTaskDelete(nullptr);
}


/* ---- Heartbeat broadcaster task ----
 *
 * MAVLink protocol layer.  PX4 marks the companion "lost" if no
 * HEARTBEAT seen for ~3s and silently rejects arm.  This is a
 * protocol detail that should never bubble up to MicroPython — once
 * sentai.link.init() succeeds, heartbeat just runs.  Auto-stops on
 * sentai_link_stop().  Same priority as the reader task.
 */
extern "C" int sentai_link_send_heartbeat(uint8_t type);   /* fwd decl */

static void link_heartbeat_task(void* arg) {
    (void)arg;
    fprintf(stderr, "sentai.link: heartbeat task started (1 Hz, "
                    "MAV_TYPE_ONBOARD_CONTROLLER)\r\n");
    while (s_hb_run.load()) {
        /* MAV_TYPE_ONBOARD_CONTROLLER = 18 — companion computer.  PX4
         * tracks heartbeats from this type as the "mission computer". */
        sentai_link_send_heartbeat(18);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    s_hb_task = nullptr;
    fprintf(stderr, "sentai.link: heartbeat task exiting\r\n");
    vTaskDelete(nullptr);
}


/* ---- Public C ABI (matches sentai_link.cc symbols) ---- */
extern "C" int sentai_link_init(uint32_t baudrate, uint8_t sysid, uint8_t compid) {
    if (s_open.load()) return 1;       /* already up */
    if (sentai_uart_claim(2) != 0) {
        return -4;                     /* owned by another UART consumer */
    }
    sentai_uart_set_baudrate(baudrate);     /* tracked for ABI compat */
    if (!sentai_uart_serial_open()) {
        sentai_uart_restore_baudrate();
        sentai_uart_release(2);
        return 0;
    }
    s_sysid = sysid;
    s_compid = compid;
    /* Spawn the reader task — bounded stack, same prio as main MP task */
    s_reader_stop.store(false);
    BaseType_t ok = xTaskCreate(link_reader_task, "link_rx",
                                  configMINIMAL_STACK_SIZE * 4,
                                  nullptr, tskIDLE_PRIORITY + 2,
                                  &s_reader_task);
    fprintf(stderr, "sentai.link: xTaskCreate -> %s (handle=%p)\r\n",
            (ok == pdPASS) ? "OK" : "FAIL",
            (void*)s_reader_task);
    if (ok != pdPASS) {
        sentai_uart_serial_close();
        sentai_uart_restore_baudrate();
        sentai_uart_release(2);
        return 0;
    }
    s_open.store(true);

    /* Auto-start the heartbeat broadcaster so PX4 keeps us as a live
     * companion.  This is part of the MAVLink protocol contract — Python
     * shouldn't have to call link.heartbeat() periodically. */
    s_hb_run.store(true);
    BaseType_t hb_ok = xTaskCreate(link_heartbeat_task, "link_hb",
                                     configMINIMAL_STACK_SIZE * 2,
                                     nullptr, tskIDLE_PRIORITY + 2,
                                     &s_hb_task);
    if (hb_ok != pdPASS) {
        fprintf(stderr, "sentai.link: WARN heartbeat task failed to start\r\n");
        s_hb_run.store(false);
    }

    fprintf(stderr, "sentai.link: init sys=%u comp=%u (UDP backend)\r\n",
            s_sysid, s_compid);
    return 1;
}


extern "C" int sentai_link_stop(void) {
    if (!s_open.load()) return 1;
    /* Stop heartbeat first so it doesn't try to write to a closed sock. */
    s_hb_run.store(false);
    for (int i = 0; i < 50 && s_hb_task != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    s_reader_stop.store(true);
    /* Bounded join: wait up to 500 ms for the task to exit on its own. */
    for (int i = 0; i < 50 && s_reader_task != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    sentai_uart_serial_close();
    sentai_uart_restore_baudrate();
    sentai_uart_release(2);
    s_open.store(false);
    return 1;
}

extern "C" int sentai_link_is_running(void) {
    return s_open.load() ? 1 : 0;
}


extern "C" void sentai_link_set_debug(int level) {
    if (level < 0) level = 0;
    if (level > 2) level = 2;
    s_debug_level = level;
}


extern "C" int sentai_link_send_heartbeat(uint8_t type) {
    if (!s_open.load()) return 0;
    mavlink_message_t msg;
    /* MAVLink defaults: state=ACTIVE (4), base_mode=0, custom_mode=0 */
    mavlink_msg_heartbeat_pack(s_sysid, s_compid, &msg,
        type,                             /* MAV_TYPE_*  */
        MAV_AUTOPILOT_INVALID,            /* non-autopilot — companion comp */
        MAV_MODE_FLAG_SAFETY_ARMED,       /* base_mode */
        0,                                /* custom_mode */
        MAV_STATE_ACTIVE);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    int len = mavlink_msg_to_send_buffer(buf, &msg);
    int w = sentai_uart_serial_write(buf, len);
    if (w > 0) s_stats.tx_heartbeat.fetch_add(1);
    if (s_debug_level >= 1) {
        fprintf(stderr, "[link.tx] HEARTBEAT type=%u len=%d (tot=%u)\r\n",
                type, w, s_stats.tx_heartbeat.load());
    }
    return w;
}


/* ---- High-level MAV_CMD wrappers (Phase 6b) ----
 *
 * Convenience C entry points for MicroPython bindings (modsentai_sim.c).
 * Each sends MAV_CMD_* via mavlink COMMAND_LONG to PX4 (target sysid=1).
 * Return 1 on send-success, 0 on link not open / send fail.
 *
 * Caller is responsible for waiting for COMMAND_ACK if needed (PX4 emits
 * ACKs in a separate MAVLink message we don't currently parse; for the
 * MVP we just send-and-pray — sufficient for arm/takeoff/land in
 * SITL).
 */
static int link_send_command_long(uint16_t command,
                                    float p1, float p2, float p3, float p4,
                                    float p5, float p6, float p7,
                                    uint8_t target_sys = 1,
                                    uint8_t target_comp = 1) {
    if (!s_open.load()) return 0;
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(s_sysid, s_compid, &msg,
        target_sys, target_comp,
        command,
        0,                  /* confirmation */
        p1, p2, p3, p4, p5, p6, p7);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    int wlen = mavlink_msg_to_send_buffer(wire, &msg);
    int w = sentai_uart_serial_write(wire, wlen);
    if (s_debug_level >= 1) {
        fprintf(stderr, "[link.tx] CMD %u (p1=%.2f) → %d bytes\r\n",
                command, (double)p1, w);
    }
    return (w > 0) ? 1 : 0;
}

extern "C" int sentai_link_send_command_long(
    uint8_t target_sys, uint8_t target_comp,
    uint16_t command, uint8_t confirmation,
    float param1, float param2, float param3, float param4,
    float param5, float param6, float param7) {
    (void)target_sys;
    (void)target_comp;
    (void)confirmation;
    return link_send_command_long(command, param1, param2, param3, param4,
                                  param5, param6, param7);
}


extern "C" int sentai_link_cmd_arm(int do_arm) {
    /* MAV_CMD_COMPONENT_ARM_DISARM (400): p1 = 1.0 arm / 0.0 disarm.
     * p2 = 21196 forces arm even if pre-arm checks fail (SITL convenience).
     */
    return link_send_command_long(400, do_arm ? 1.0f : 0.0f, 21196.0f,
                                    0,0,0,0,0);
}


extern "C" int sentai_link_cmd_takeoff(float altitude_m) {
    /* MAV_CMD_NAV_TAKEOFF (22): p7 = altitude (m).
     *
     * IMPORTANT (PX4 issue #21601): lat/lon=0 is "arbitrary coords"
     * and triggers "Disarmed by auto preflight disarming" or wild
     * flight behaviour.  Pass NaN for lat/lon/yaw → PX4 interprets
     * as "use current/home position".
     */
    return link_send_command_long(22,
        /* p1 min_pitch */ 0,
        /* p2 unused   */ 0,
        /* p3 unused   */ 0,
        /* p4 yaw      */ NAN,
        /* p5 lat      */ NAN,
        /* p6 lon      */ NAN,
        /* p7 alt      */ altitude_m);
}


extern "C" int sentai_link_cmd_land(void) {
    /* MAV_CMD_NAV_LAND (21): land at current XY, descend to ground. */
    return link_send_command_long(21, 0,0,0,0, 0,0,0);
}


/* ---- Task #47: PX4 backend move() ---------------------------------- *
 * SET_POSITION_TARGET_LOCAL_NED with MAV_FRAME_LOCAL_OFFSET_NED (=7).
 * Body of the message specifies an OFFSET in local-NED axes from the
 * vehicle's current position.  PX4 EKF2 + position controller handle
 * the trajectory; mission code just sends one message + sleeps for
 * the expected duration (mirrors cf2 HL Commander go_to semantics).
 *
 * Args are ENU deltas (matching cf2 stateEstimate frame); we translate
 * to NED offsets here so the mission API stays uniform.
 *
 *   dx (east_enu)  → dy_NED
 *   dy (north_enu) → dx_NED
 *   dz (up_enu)    → -dz_NED
 *
 * type_mask leaves position bits 0..2 ACTIVE and disables vel/accel
 * (bits 3..8) and yaw rate (bit 11); bit 10 (yaw setpoint) is also
 * disabled — we let PX4 hold whatever yaw it had unless caller is
 * explicit (servo.move(dyaw=0) maps to NaN here).
 */
extern "C" int sentai_link_cmd_move(float dx_enu, float dy_enu,
                                     float dz_enu, float dyaw_rad) {
    if (!s_open.load()) return 0;
    float dx_ned = dy_enu;
    float dy_ned = dx_enu;
    float dz_ned = -dz_enu;
    /* MAV_FRAME_LOCAL_OFFSET_NED = 7.
     * type_mask: bits set = "ignore".  Position bits (0,1,2) = USE.
     * vel (3,4,5), accel (6,7,8) = IGNORE.  yaw (10) = USE iff caller
     * passes finite dyaw; yaw_rate (11) always IGNORE.
     */
    uint16_t type_mask = 0;
    type_mask |= (1u << 3) | (1u << 4) | (1u << 5);   /* ignore vel */
    type_mask |= (1u << 6) | (1u << 7) | (1u << 8);   /* ignore accel */
    type_mask |= (1u << 11);                           /* ignore yaw_rate */
    float yaw_arg = dyaw_rad;
    if (!std::isfinite(dyaw_rad) || dyaw_rad == 0.0f) {
        type_mask |= (1u << 10);
        yaw_arg = 0.0f;
    }
    mavlink_message_t msg;
    mavlink_msg_set_position_target_local_ned_pack(
        s_sysid, s_compid, &msg,
        /* time_boot_ms */ (uint32_t)0,
        /* target_system  */ s_stats.last_peer_sysid.load(),
        /* target_component*/ s_stats.last_peer_compid.load(),
        /* coordinate_frame*/ 7,   /* MAV_FRAME_LOCAL_OFFSET_NED */
        type_mask,
        dx_ned, dy_ned, dz_ned,
        0, 0, 0,
        0, 0, 0,
        yaw_arg, 0);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    int wlen = mavlink_msg_to_send_buffer(wire, &msg);
    int w = sentai_uart_serial_write(wire, wlen);
    return (w > 0) ? 1 : 0;
}


extern "C" int sentai_link_send_flow(float dx_rad, float dy_rad,
                                       uint32_t dt_us, uint8_t quality,
                                       float distance_m) {
    /* MAVLINK_MSG_ID_OPTICAL_FLOW_RAD (106).  PX4 v1.14 EKF2 fuses
     * this when EKF2_AID_MASK has OPT_FLOW bit set AND the message
     * carries valid integration_time + distance.
     *
     * Fields (matches PX4 handle_message_optical_flow_rad):
     *   integrated_x / _y      → cumulative angular flow (radians)
     *   integration_time_us    → time window over which integrated
     *   quality                → 0..255, threshold by EKF2_OF_QMIN
     *   integrated_xgyro/ygyro/zgyro → IMU de-rotation (NaN to defer)
     *   distance               → rangefinder reading (m), <0 = unknown
     */
    if (!s_open.load()) return 0;
    mavlink_message_t msg;
    float nan_v = NAN;
    mavlink_msg_optical_flow_rad_pack(s_sysid, s_compid, &msg,
        (uint64_t)dt_us /* time_usec since boot (approx, PX4 ignores) */,
        0 /* sensor_id */,
        dt_us,
        dx_rad, dy_rad,
        nan_v, nan_v, nan_v /* integrated_xgyro/ygyro/zgyro — let PX4 derotate */,
        20 /* temperature, centidegC, unused */,
        quality,
        (uint32_t)dt_us /* time_delta_distance_us */,
        distance_m);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    int wlen = mavlink_msg_to_send_buffer(wire, &msg);
    int w = sentai_uart_serial_write(wire, wlen);
    if (s_debug_level >= 2) {
        fprintf(stderr, "[link.tx] FLOW dx=%.4f dy=%.4f dt=%uus q=%u d=%.2f → %d\r\n",
                (double)dx_rad, (double)dy_rad, dt_us, quality, (double)distance_m, w);
    }
    return (w > 0) ? 1 : 0;
}


/* ---- C-side flow forwarder ----
 *
 * Reads g_flow snapshot published by sim/camera_bridge_recv.c, converts
 * mgrid → radians (1 L0 grid-px = 12.6 mrad @ HFOV 58°/640 × 8× decim,
 * 1 mgrid = 1/1000 grid-px → 12.6e-6 rad), and sends OPTICAL_FLOW_RAD
 * directly via the C send_flow path.
 *
 * Python role is on/off only — once started, the task runs at
 * tskIDLE_PRIORITY+2 (same as link reader) and never crosses MP VM.
 * Parity with ARM HW where Crazy radio bridge auto-inits in firmware
 * before /main.py (see memory: project_crazyflie_radio_bridge.md).
 */
extern "C" {
typedef struct {
    volatile uint32_t seq;
    volatile int32_t  dx_q1000;
    volatile int32_t  dy_q1000;
    volatile uint32_t conf;
    volatile uint64_t latency_us;
    volatile int32_t  dz_q1000;
    volatile uint32_t dz_conf;
} sim_flow_snapshot_t;
const sim_flow_snapshot_t* sim_camera_flow_snapshot(void);
}

/* 1 L0 grid-pixel = 12.6 mrad (HFOV 58° / 640 px × 8× decimation).
 * Snapshot is in milli-grid (1000 = 1 grid-px), so:
 *   rad = (dx_q1000 / 1000) * 0.0126 = dx_q1000 * 12.6e-6
 */
static constexpr float MGRID_TO_RAD = 12.6e-6f;

static void link_flow_forward_task(void* arg) {
    (void)arg;
    const sim_flow_snapshot_t* fs = sim_camera_flow_snapshot();
    uint32_t last_seq = 0;
    TickType_t last_tick = xTaskGetTickCount();
    fprintf(stderr, "sentai.link: flow forwarder task started (dist=%.2fm)\r\n",
            (double)s_fwd_distance_m);
    while (s_fwd_run.load()) {
        /* Snapshot read with seq fence to detect tearing. */
        uint32_t s0, s1;
        int32_t  dx_q, dy_q;
        uint32_t conf;
        int retry = 2;
        do {
            s0 = fs->seq;
            dx_q = fs->dx_q1000;
            dy_q = fs->dy_q1000;
            conf = fs->conf;
            s1 = fs->seq;
        } while (s0 != s1 && --retry > 0);

        if (s0 != 0 && s0 != last_seq) {
            TickType_t now = xTaskGetTickCount();
            uint32_t dt_ms = (uint32_t)(now - last_tick);
            uint32_t dt_us = (dt_ms == 0) ? 1000U : (dt_ms * 1000U);
            last_tick = now;
            last_seq = s0;

            float dx_rad = (float)dx_q * MGRID_TO_RAD;
            float dy_rad = (float)dy_q * MGRID_TO_RAD;
            /* PX4 EKF rejects quality=0 (with EKF2_OF_QMIN>0).  When the
             * drone is static, our phase-corr emits conf=0 because the
             * duplicate-CRC fix skips identical-frame computation (s091
             * commit cc5aef1a).  But "no motion detected over static
             * scene" is a VALID measurement for PX4 to incorporate as
             * dx=0 dy=0.  Floor quality at 50 so EKF accepts it. */
            uint8_t q = (conf == 0) ? 50
                      : (conf > 255) ? 255 : (uint8_t)conf;

            if (sentai_link_send_flow(dx_rad, dy_rad, dt_us, q,
                                       s_fwd_distance_m)) {
                s_stats.tx_flow.fetch_add(1);
            }
            if (s_debug_level >= 2) {
                fprintf(stderr, "[link.fwd] seq=%u dx=%.4f dy=%.4f dt=%uus "
                                "q=%u d=%.2f\r\n",
                        s0, (double)dx_rad, (double)dy_rad, dt_us, q,
                        (double)s_fwd_distance_m);
            }
        }
        /* Bounded poll — 50 Hz cap matches typical camera bridge cadence. */
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    s_fwd_task = nullptr;
    fprintf(stderr, "sentai.link: flow forwarder task exiting\r\n");
    vTaskDelete(nullptr);
}


extern "C" int sentai_link_flow_forward(int enable) {
    if (enable) {
        if (s_fwd_run.load()) return 1;     /* already running */
        if (!s_open.load()) return 0;       /* link must be up first */
        s_fwd_run.store(true);
        BaseType_t ok = xTaskCreate(link_flow_forward_task, "link_fwd",
                                      configMINIMAL_STACK_SIZE * 4,
                                      nullptr, tskIDLE_PRIORITY + 2,
                                      &s_fwd_task);
        if (ok != pdPASS) {
            s_fwd_run.store(false);
            return 0;
        }
        return 1;
    } else {
        if (!s_fwd_run.load()) return 1;    /* already stopped */
        s_fwd_run.store(false);
        /* Bounded join: wait up to 500 ms for task to exit. */
        for (int i = 0; i < 50 && s_fwd_task != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        return 1;
    }
}


extern "C" int sentai_link_flow_set_distance(float dist_m) {
    if (dist_m < 0.05f) dist_m = 0.05f;
    if (dist_m > 100.0f) dist_m = 100.0f;
    s_fwd_distance_m = dist_m;
    return 1;
}


extern "C" int sentai_link_cmd_set_mode(uint8_t main_mode, uint8_t sub_mode) {
    /* MAV_CMD_DO_SET_MODE (176).  PX4 custom_mode packing:
     *   p1 = base_mode (1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED).
     *   p2 = main_mode (PX4_CUSTOM_MAIN_MODE_*: 1=MANUAL, 2=ALTCTL,
     *        3=POSCTL, 4=AUTO, 5=ACRO, 6=OFFBOARD, 7=STABILIZED, 8=RATTITUDE)
     *   p3 = sub_mode (for AUTO: 2=TAKEOFF, 3=LOITER, 5=LAND, etc.)
     */
    return link_send_command_long(176, 1.0f /* CUSTOM enabled */,
                                    (float)main_mode, (float)sub_mode,
                                    0,0,0,0);
}


extern "C" int sentai_link_send_statustext(uint8_t severity, const char* text) {
    if (!s_open.load() || !text) return 0;
    /* STATUSTEXT is 50 chars max; bounded copy. */
    char buf50[51] = {0};
    size_t n = strnlen(text, 50);
    memcpy(buf50, text, n);
    mavlink_message_t msg;
    mavlink_msg_statustext_pack(s_sysid, s_compid, &msg,
        severity, buf50, 0 /* id */, 0 /* chunk_seq */);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    int len = mavlink_msg_to_send_buffer(wire, &msg);
    int w = sentai_uart_serial_write(wire, len);
    if (w > 0) s_stats.tx_statustext.fetch_add(1);
    return w;
}


/* ---- Stats accessor for Python diag ---- */
extern "C" void sentai_link_get_stats(uint32_t out[9]) {
    if (!out) return;
    out[0] = s_stats.tx_heartbeat.load();
    out[1] = s_stats.tx_statustext.load();
    out[2] = s_stats.rx_total.load();
    out[3] = s_stats.rx_heartbeat.load();
    out[4] = s_stats.rx_other.load();
    out[5] = s_stats.rx_parse_err.load();
    out[6] = s_stats.last_peer_sysid.load();
    out[7] = s_stats.last_peer_compid.load();
    out[8] = s_stats.tx_flow.load();
}


/* ---- Stubs for unused-in-SIM bits referenced by modsentai_link.c ---- */
extern "C" int sentai_mesh_is_running(void) {
    /* No mesh in SIM. */
    return 0;
}

extern "C" uint32_t sentai_mesh_my_node_num(void) {
    return 0;
}


/* ---- Detection/Update senders — SIM stub.  Real impl lives on ARM in
 *      sentai_link.cc; SIM just no-ops with success so modsentai_link.c
 *      doesn't choke on link errors.  REPL test doesn't need detections. */
extern "C" int sentai_link_send_vision(
    uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
    uint8_t, uint8_t, uint8_t, uint8_t,
    uint32_t, uint32_t,
    int32_t, int32_t, int16_t, uint8_t) {
    return 0;
}

extern "C" int sentai_link_send_vision_update(
    uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
    uint8_t, uint8_t, uint8_t, uint8_t,
    uint32_t, uint32_t,
    int32_t, int32_t, uint8_t) {
    return 0;
}

extern "C" int sentai_link_send_vision_delete(
    uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
    uint32_t, uint32_t, uint32_t,
    int32_t, int32_t, uint8_t) {
    return 0;
}

extern "C" int sentai_link_send_obstacle_distance(
    const uint16_t*, uint8_t, uint16_t, uint16_t,
    float, float, uint8_t, uint8_t) {
    return 0;
}

extern "C" int sentai_link_send_obstacles_from_tracker(
    uint16_t, uint16_t, float, uint8_t, uint8_t, float, uint8_t, uint8_t) {
    return 0;
}

extern "C" int sentai_link_send_obstacles_from_points(
    const int32_t*, const uint16_t*, int,
    uint16_t, uint16_t, uint8_t, float, uint8_t, uint8_t) {
    return 0;
}

typedef struct { uint8_t _opaque[296]; } link_rx_msg_t;
static_assert(sizeof(mavlink_message_t) <= sizeof(link_rx_msg_t),
              "link_rx_msg_t must hold mavlink_message_t");

extern "C" int sentai_link_send_position_target_local_ned(
    uint8_t target_sys, uint8_t target_comp,
    uint8_t coord_frame, uint16_t type_mask,
    float x, float y, float z,
    float vx, float vy, float vz,
    float yaw, float yaw_rate) {
    if (!s_open.load()) return -1;
    const uint32_t time_boot_ms =
        (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    mavlink_message_t msg;
    mavlink_msg_set_position_target_local_ned_pack(
        s_sysid, s_compid, &msg,
        time_boot_ms,
        target_sys, target_comp,
        coord_frame, type_mask,
        x, y, z,
        vx, vy, vz,
        0.0f, 0.0f, 0.0f,
        yaw, yaw_rate);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    const int wlen = mavlink_msg_to_send_buffer(wire, &msg);
    const int w = sentai_uart_serial_write(wire, wlen);
    return (w > 0) ? w : -1;
}

extern "C" int sentai_link_available(void) {
    return 0;
}

extern "C" int sentai_link_receive(link_rx_msg_t*) {
    return 0;
}

extern "C" int sentai_link_receive_wait(link_rx_msg_t*, int timeout_ms) {
    if (timeout_ms > 0) vTaskDelay(pdMS_TO_TICKS((TickType_t)timeout_ms));
    return 0;
}

static inline mavlink_message_t link_rx_unpack(const link_rx_msg_t* m) {
    mavlink_message_t msg;
    memset(&msg, 0, sizeof(msg));
    if (m) memcpy(&msg, m, sizeof(msg));
    return msg;
}

extern "C" uint32_t sentai_link_rx_msgid(const link_rx_msg_t* m) {
    return m ? link_rx_unpack(m).msgid : 0u;
}
extern "C" uint8_t sentai_link_rx_sysid(const link_rx_msg_t* m) {
    return m ? link_rx_unpack(m).sysid : 0u;
}
extern "C" uint8_t sentai_link_rx_compid(const link_rx_msg_t* m) {
    return m ? link_rx_unpack(m).compid : 0u;
}
extern "C" uint8_t sentai_link_rx_seq(const link_rx_msg_t* m) {
    return m ? link_rx_unpack(m).seq : 0u;
}
extern "C" uint8_t sentai_link_rx_len(const link_rx_msg_t* m) {
    return m ? link_rx_unpack(m).len : 0u;
}

extern "C" void sentai_link_rx_local_pos(
    const link_rx_msg_t* m, uint32_t* time_boot_ms,
    float* x, float* y, float* z, float* vx, float* vy, float* vz) {
    mavlink_local_position_ned_t pos{};
    if (m) {
        const mavlink_message_t msg = link_rx_unpack(m);
        mavlink_msg_local_position_ned_decode(&msg, &pos);
    }
    if (time_boot_ms) *time_boot_ms = pos.time_boot_ms;
    if (x) *x = pos.x;
    if (y) *y = pos.y;
    if (z) *z = pos.z;
    if (vx) *vx = pos.vx;
    if (vy) *vy = pos.vy;
    if (vz) *vz = pos.vz;
}

extern "C" void sentai_link_rx_global_pos(
    const link_rx_msg_t* m, uint32_t* time_boot_ms,
    int32_t* lat, int32_t* lon, int32_t* alt, int32_t* relative_alt,
    int16_t* vx, int16_t* vy, int16_t* vz, uint16_t* hdg) {
    mavlink_global_position_int_t gpos{};
    if (m) {
        const mavlink_message_t msg = link_rx_unpack(m);
        mavlink_msg_global_position_int_decode(&msg, &gpos);
    }
    if (time_boot_ms) *time_boot_ms = gpos.time_boot_ms;
    if (lat) *lat = gpos.lat;
    if (lon) *lon = gpos.lon;
    if (alt) *alt = gpos.alt;
    if (relative_alt) *relative_alt = gpos.relative_alt;
    if (vx) *vx = gpos.vx;
    if (vy) *vy = gpos.vy;
    if (vz) *vz = gpos.vz;
    if (hdg) *hdg = gpos.hdg;
}

extern "C" void sentai_link_rx_statustext(
    const link_rx_msg_t* m,
    uint8_t* severity,
    char text_out[51],
    uint16_t* id,
    uint8_t* chunk_seq) {
    mavlink_statustext_t st{};
    if (m) {
        const mavlink_message_t msg = link_rx_unpack(m);
        mavlink_msg_statustext_decode(&msg, &st);
    }
    if (severity) *severity = st.severity;
    if (id) *id = st.id;
    if (chunk_seq) *chunk_seq = st.chunk_seq;
    if (text_out) {
        memcpy(text_out, st.text, 50);
        text_out[50] = '\0';
    }
}

extern "C" void sentai_link_rx_command_long(
    const link_rx_msg_t* m,
    uint8_t* target_sys, uint8_t* target_comp,
    uint16_t* command, uint8_t* confirmation,
    float* p1, float* p2, float* p3, float* p4,
    float* p5, float* p6, float* p7) {
    mavlink_command_long_t cmd{};
    if (m) {
        const mavlink_message_t msg = link_rx_unpack(m);
        mavlink_msg_command_long_decode(&msg, &cmd);
    }
    if (target_sys) *target_sys = cmd.target_system;
    if (target_comp) *target_comp = cmd.target_component;
    if (command) *command = cmd.command;
    if (confirmation) *confirmation = cmd.confirmation;
    if (p1) *p1 = cmd.param1;
    if (p2) *p2 = cmd.param2;
    if (p3) *p3 = cmd.param3;
    if (p4) *p4 = cmd.param4;
    if (p5) *p5 = cmd.param5;
    if (p6) *p6 = cmd.param6;
    if (p7) *p7 = cmd.param7;
}

extern "C" void sentai_link_rx_attitude(
    const link_rx_msg_t* m,
    uint32_t* time_boot_ms,
    float* roll, float* pitch, float* yaw,
    float* rollspeed, float* pitchspeed, float* yawspeed) {
    mavlink_attitude_t att{};
    if (m) {
        const mavlink_message_t msg = link_rx_unpack(m);
        mavlink_msg_attitude_decode(&msg, &att);
    }
    if (time_boot_ms) *time_boot_ms = att.time_boot_ms;
    if (roll) *roll = att.roll;
    if (pitch) *pitch = att.pitch;
    if (yaw) *yaw = att.yaw;
    if (rollspeed) *rollspeed = att.rollspeed;
    if (pitchspeed) *pitchspeed = att.pitchspeed;
    if (yawspeed) *yawspeed = att.yawspeed;
}

extern "C" int sentai_link_get_pose(sentai_link_pose_t* out) {
    if (!out) return 0;
    taskENTER_CRITICAL();
    *out = s_px4_pose;
    taskEXIT_CRITICAL();
    return (out->have_lpos && out->have_att) ? 1 : 0;
}

extern "C" int sentai_link_is_hil(void) {
    return 1;  // POSIX SIM runs in simulated environment
}

extern "C" void sentai_link_anchor_home(void) {
    taskENTER_CRITICAL();
    if (s_px4_pose.have_lpos) {
        s_px4_pose.home_x = s_px4_pose.x;
        s_px4_pose.home_y = s_px4_pose.y;
        if (!s_px4_pose.home_set ||
            (s_px4_pose.rel_alt > -2.0f && s_px4_pose.rel_alt < 2.0f)) {
            const float ra = (s_px4_pose.rel_alt > 0.0f) ? s_px4_pose.rel_alt : 0.0f;
            s_px4_pose.home_z = s_px4_pose.z + ra;
            s_px4_pose.home_set = 1u;
        }
    }
    taskEXIT_CRITICAL();
}

extern "C" void sentai_link_set_rx_filter(int enable) {
    s_rx_filter_telem.store(enable ? 1 : 0, std::memory_order_relaxed);
}

/* ---- LinkTxTask ABI shims (ARM sentai_link_tx_task.cc) ----
 * SIM auto-runs link_heartbeat_task in sentai_link_init() and has no
 * ARM geom/obstacle TX worker.  say_async forwards directly to
 * sentai_link_send_statustext (bounded); unsupported stream knobs
 * return -ENOSYS / no-op honestly. */
extern "C" int sentai_link_tx_start(int auto_hb_type) {
    (void)auto_hb_type;
    return -ENOSYS;
}

extern "C" int sentai_link_tx_stop(void) {
    return 0;
}

extern "C" int sentai_link_tx_running(void) {
    return 0;
}

extern "C" int sentai_link_say_async(const char* text, uint8_t severity, int rep) {
    if (!text || !text[0]) return 0;
    if (rep < 1) rep = 1;
    if (rep > 4) rep = 4;
    int last_rc = 0;
    for (int i = 0; i < rep; ++i) {
        last_rc = sentai_link_send_statustext(severity, text);
    }
    return last_rc;
}

extern "C" void sentai_link_set_map_stream(int enable) {
    (void)enable;
}

extern "C" int sentai_link_trigger_map_dump(void) {
    return -ENOSYS;
}

extern "C" void sentai_link_set_obs_stream(int mode, uint16_t cm, int dur_s) {
    (void)mode;
    (void)cm;
    (void)dur_s;
}
