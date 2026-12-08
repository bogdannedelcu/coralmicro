// MAVLink v2 bridge — uses official c_library_v2 (header-only)
//
// RX: FreeRTOS task feeds UART bytes into mavlink_parse_char(), queues
//     decoded messages as link_rx_msg_t (wrapping mavlink_message_t).
// TX: pack with mavlink_msg_*_pack(), serialize with mavlink_msg_to_send_buffer(),
//     write to UART under mutex.
// VisionMessage TX: nanopb-encode → base64 → chunked STATUSTEXT (id + chunk_seq).

#include "sentai_link.h"
#include "sentai_tracker.h"
#include "sentai_vision_common.h"
#include "sentai_error.h"
#include "sentai_health.h"
#include "libs/base/timer.h"

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/queue.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include <pb_encode.h>
#include "generated/visionmesh.pb.h"

// Shared vision model name globals (COM-H1(e): single definition shared by link & mesh)
extern "C" {
char     g_vision_model_name[VISION_MODEL_NAME_MAX + 1] = {0};
bool     g_vision_model_dirty = false;
uint32_t g_vision_model_gen = 0;
}

// Existing UART bridge functions (from modsentai_hal.cc)
extern "C" {
extern int  sentai_uart_claim(int owner);
extern void sentai_uart_release(int owner);
extern int  sentai_uart_owner(void);
extern int  sentai_uart_serial_open(void);
extern void sentai_uart_serial_close(void);
extern int  sentai_uart_serial_is_open(void);
extern int  sentai_uart_serial_write(const uint8_t* buf, int size);
extern int  sentai_uart_serial_read(uint8_t* buf, int max_size, int timeout_ms);
extern int  sentai_uart_serial_available(void);
extern void sentai_uart_set_baudrate(uint32_t baudrate);
extern void sentai_uart_restore_baudrate(void);
extern uint32_t sentai_mesh_my_node_num(void);
}

static constexpr int kUartOwnerLink = 2;

// ===================== Module state =====================
static volatile int      g_link_running = 0;
static volatile int      g_link_task_active = 0;
static volatile uint32_t g_link_baudrate = 0;
static volatile int      g_link_debug = 0;  // 0=off, 1=summary, 2=hex
static TaskHandle_t      g_link_rx_task = nullptr;
static constexpr uint32_t kLinkRxStackWords = 6144u / sizeof(StackType_t);
static StaticTask_t      s_link_rx_tcb;
static StackType_t       s_link_rx_stack[kLinkRxStackWords]
    __attribute__((section(".sdram_bss"), aligned(8)));
// Persistent static RTOS primitives (COM-C2: never deleted, zero UAF)
static StaticQueue_t     s_link_rx_queue_buf;
static uint8_t           s_link_rx_queue_storage[LINK_RX_QUEUE_DEPTH * sizeof(link_rx_msg_t)]
    __attribute__((section(".sdram_bss"), aligned(4)));
static QueueHandle_t     g_link_rx_queue = nullptr;
static StaticSemaphore_t s_link_tx_mutex_buf;
static SemaphoreHandle_t g_link_tx_mutex = nullptr;
static StaticSemaphore_t s_link_vision_mutex_buf;
static SemaphoreHandle_t g_link_vision_mutex = nullptr;
static StaticSemaphore_t s_link_exit_sem_buf;
static SemaphoreHandle_t g_link_exit_sem = nullptr;
static uint8_t           g_link_sysid = 1;
static uint8_t           g_link_compid = 191;  // MAV_COMP_ID_ONBOARD_COMPUTER
static uint16_t          g_link_vision_msg_id = 1; // auto-increment for STATUSTEXT chunking

static void link_ensure_primitives(void) {
    taskENTER_CRITICAL();
    if (!g_link_rx_queue) {
        g_link_rx_queue = xQueueCreateStatic(
            LINK_RX_QUEUE_DEPTH, sizeof(link_rx_msg_t),
            s_link_rx_queue_storage, &s_link_rx_queue_buf);
    }
    if (!g_link_tx_mutex) {
        g_link_tx_mutex = xSemaphoreCreateMutexStatic(&s_link_tx_mutex_buf);
    }
    if (!g_link_vision_mutex) {
        g_link_vision_mutex = xSemaphoreCreateMutexStatic(&s_link_vision_mutex_buf);
    }
    if (!g_link_exit_sem) {
        g_link_exit_sem = xSemaphoreCreateBinaryStatic(&s_link_exit_sem_buf);
    }
    taskEXIT_CRITICAL();
}

// ===================== Health counters (P0 robustness) =====================
static volatile uint32_t g_link_tx_ok = 0;       // successful TX
static volatile uint32_t g_link_tx_fail = 0;     // TX errors (UART)
static volatile uint32_t g_link_tx_timeout = 0;  // mutex timeout (critical!)
static volatile uint32_t g_link_rx_ok = 0;       // messages received
static volatile uint32_t g_link_rx_dropped = 0;  // queue full drops

// Latest PX4 pose snapshot updated directly in C++ RX task (consumed by GeomTask & NavTask)
static sentai_link_pose_t s_px4_pose = {};
static volatile int s_rx_filter_telem = 0;

// ---- EXP-s288: pose stream rate (requested from PX4, measured here, required before arming) ----
// Index: 0 = ATTITUDE, 1 = LOCAL_POSITION_NED, 2 = GLOBAL_POSITION_INT.
static constexpr uint32_t kRateMsgId[3]   = {MAVLINK_MSG_ID_ATTITUDE, MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                                             MAVLINK_MSG_ID_GLOBAL_POSITION_INT};
static constexpr uint32_t kRateWantHz[3]  = {50u, 50u, 10u};   // asked from PX4 (MAV_CMD_SET_MESSAGE_INTERVAL)
static constexpr uint32_t kRateMinHz[3]   = {20u, 20u, 4u};    // below this: no arming, no take-off
// Newest message older than this: stream lost.  (GLOBAL_POSITION_INT was irregular, 1-8 Hz, while PX4
// flooded the port with 430 frames per second; with the unused streams off it is a steady 10 Hz.)
static constexpr uint32_t kRateMaxAgeMs[3] = {300u, 300u, 1000u};
static constexpr uint32_t kRateWindowMs   = 1000u;
static constexpr uint32_t kRateRequestMs  = 2000u;             // at most one request round per 2 s
static volatile uint32_t s_rate_cnt[3]     = {0, 0, 0};
static volatile uint32_t s_rate_hz_x10[3]  = {0, 0, 0};
static volatile uint32_t s_rate_last_ms[3] = {0, 0, 0};
static volatile uint32_t s_rate_requests   = 0;
static uint32_t s_rate_win_ms = 0, s_rate_req_ms = 0;
// Loss on the wire from PX4 (sysid 1, compid 1): every frame carries a running sequence number, so a jump
// is the number of frames PX4 sent and this board did not decode.
static volatile uint32_t s_px4_frames = 0, s_px4_lost = 0, s_rx_bytes = 0;
// PX4 autopilot HEARTBEAT HIL state: -1 = no heartbeat yet, 0 = real flight, 1 = HIL.
static volatile int s_px4_hil_state = -1;
static volatile uint8_t s_px4_base_mode = 0;
static uint8_t s_px4_seq = 0;
static bool s_px4_seq_valid = false;
// Streams of PX4 this board has no use for are switched off on this port (interval -1), as they show up.
// PX4 "Onboard" mode sends about 430 frames per second here; the board uses four message types.
static constexpr uint32_t kKeepMsgId[] = {MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_ATTITUDE,
    MAVLINK_MSG_ID_LOCAL_POSITION_NED, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, MAVLINK_MSG_ID_STATUSTEXT,
    MAVLINK_MSG_ID_COMMAND_ACK, MAVLINK_MSG_ID_COMMAND_LONG, MAVLINK_MSG_ID_EXTENDED_SYS_STATE};
static constexpr int kUnwantedSlots = 32;          // distinct unwanted message ids tracked
static constexpr int kUnwantedPerTick = 4;         // at most this many "off" commands per second
static uint32_t s_unw_id[kUnwantedSlots];
static uint16_t s_unw_cnt[kUnwantedSlots];
static int s_unw_n = 0, s_unw_next = 0;
static volatile uint32_t s_unw_cmds = 0;

static void link_note_unwanted(uint32_t msgid) {
    for (size_t k = 0; k < sizeof(kKeepMsgId) / sizeof(kKeepMsgId[0]); ++k) if (kKeepMsgId[k] == msgid) return;
    for (int k = 0; k < s_unw_n; ++k) {
        if (s_unw_id[k] == msgid) { if (s_unw_cnt[k] < 0xFFFFu) s_unw_cnt[k]++; return; }
    }
    if (s_unw_n < kUnwantedSlots) { s_unw_id[s_unw_n] = msgid; s_unw_cnt[s_unw_n] = 1; s_unw_n++; }
}

static void link_rate_note(int idx, uint32_t now_ms) {
    s_rate_cnt[idx] = s_rate_cnt[idx] + 1u;
    s_rate_last_ms[idx] = now_ms;
}

static bool link_rates_ok(uint32_t now_ms) {
    for (int i = 0; i < 3; ++i) {
        if (s_rate_hz_x10[i] < kRateMinHz[i] * 10u) return false;
        const int32_t diff = (int32_t)(now_ms - s_rate_last_ms[i]);
        const uint32_t age = (diff < 0) ? 0u : (uint32_t)diff;
        if (age > kRateMaxAgeMs[i]) return false;
    }
    return true;
}

static bool str_contains_ci(const char* hay, const char* needle) {
    if (!hay || !needle || !*needle) return false;
    for (const char* p = hay; *p; ++p) {
        const char* a = p;
        const char* b = needle;
        while (*a && *b) {
            char ca = (*a >= 'A' && *a <= 'Z') ? (*a + 32) : *a;
            char cb = (*b >= 'A' && *b <= 'Z') ? (*b + 32) : *b;
            if (ca != cb) break;
            ++a; ++b;
        }
        if (!*b) return true;
    }
    return false;
}

// Timeout for TX mutex (ms) - enough for UART write, not infinite
static const TickType_t kLinkTxMutexTimeout = pdMS_TO_TICKS(100);
static const int        kLinkTxRetries = 3;

// ===================== Base64 encoder =====================
static const char b64_table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static int base64_encode(const uint8_t* src, int src_len, char* dst, int dst_max) {
    int j = 0;
    for (int i = 0; i < src_len && j + 4 <= dst_max; i += 3) {
        uint32_t a = src[i];
        uint32_t b = (i + 1 < src_len) ? src[i + 1] : 0;
        uint32_t c = (i + 2 < src_len) ? src[i + 2] : 0;
        uint32_t triple = (a << 16) | (b << 8) | c;
        dst[j++] = b64_table[(triple >> 18) & 0x3F];
        dst[j++] = b64_table[(triple >> 12) & 0x3F];
        dst[j++] = (i + 1 < src_len) ? b64_table[(triple >> 6) & 0x3F] : '=';
        dst[j++] = (i + 2 < src_len) ? b64_table[triple & 0x3F] : '=';
    }
    if (j < dst_max) dst[j] = '\0';
    return j;
}

// NASA JPL stack hygiene: static TX message + wire buffers protected by g_link_tx_mutex
// (eliminates ~580 B of mavlink_message_t + wire buffer stack usage on EVERY caller task!).
static mavlink_message_t s_tx_msg;
static uint8_t           s_tx_wire[MAVLINK_MAX_PACKET_LEN];

static bool link_tx_lock(void) {
    if (!g_link_tx_mutex) return false;
    for (int retry = 0; retry < kLinkTxRetries; retry++) {
        if (xSemaphoreTake(g_link_tx_mutex, kLinkTxMutexTimeout) == pdTRUE) {
            return true;
        }
    }
    g_link_tx_timeout++;
    sentai_health_timeout(SUBSYS_LINK);
    SERR_LOG(SERR_LINK_TX_TIMEOUT, g_link_tx_timeout);
    return false;
}

// Must be called with g_link_tx_mutex HELD; releases g_link_tx_mutex before returning!
static int link_send_locked(mavlink_message_t* msg) {
    if (!g_link_running) {
        xSemaphoreGive(g_link_tx_mutex);
        return -1;
    }
    uint16_t len = mavlink_msg_to_send_buffer(s_tx_wire, msg);
    if (len == 0) {
        xSemaphoreGive(g_link_tx_mutex);
        return -1;
    }

    if (g_link_debug >= 1) {
        printf("[link] TX msgid=%lu sysid=%u compid=%u seq=%u len=%u wire=%u\r\n",
               (unsigned long)msg->msgid, msg->sysid, msg->compid,
               msg->seq, msg->len, len);
    }
    if (g_link_debug >= 2) {
        printf("[link] TX hex:");
        for (int i = 0; i < (int)len && i < 32; i++)
            printf(" %02X", s_tx_wire[i]);
        if (len > 32) printf(" ...");
        printf("\r\n");
    }

    int n = sentai_uart_serial_write(s_tx_wire, (int)len);
    xSemaphoreGive(g_link_tx_mutex);

    if (n == (int)len) {
        g_link_tx_ok++;
        sentai_health_success(SUBSYS_LINK);
        return 0;
    } else {
        g_link_tx_fail++;
        sentai_health_fail(SUBSYS_LINK);
        SERR_LOG(SERR_LINK_TX_FAIL, n);
        return -2;
    }
}

// ===================== RX task =====================
// Once per window: publish the measured rates; while a stream is below the wanted rate, ask PX4 again
// (rate limited, so a silent autopilot costs three short frames every 2 s and nothing else).
static void link_rate_tick(uint32_t now_ms) {
    const uint32_t el = now_ms - s_rate_win_ms;
    if (el < kRateWindowMs) return;
    // Unwanted streams seen during the last window: switch off a few of them, round robin.
    int sent = 0;
    for (int k = 0; k < s_unw_n && sent < kUnwantedPerTick; ++k) {
        const int idx = (s_unw_next + k) % s_unw_n;
        if (s_unw_cnt[idx] == 0) continue;
        s_unw_cnt[idx] = 0;
        if (!link_tx_lock()) break;
        mavlink_msg_command_long_pack(g_link_sysid, g_link_compid, &s_tx_msg, 1, 1, MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                      static_cast<float>(s_unw_id[idx]), -1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        (void)link_send_locked(&s_tx_msg);
        s_unw_cmds = s_unw_cmds + 1u;
        ++sent;
        s_unw_next = (idx + 1) % s_unw_n;
    }
    bool low = false;
    for (int i = 0; i < 3; ++i) {
        const uint32_t hz10 = (s_rate_cnt[i] * 10000u) / el;
        s_rate_cnt[i] = 0;
        s_rate_hz_x10[i] = hz10;
        if (hz10 < (kRateWantHz[i] * 8u)) low = true;          // below 80 % of the wanted rate
    }
    s_rate_win_ms = now_ms;
    if (!low || (now_ms - s_rate_req_ms) < kRateRequestMs) return;
    s_rate_req_ms = now_ms;
    s_rate_requests = s_rate_requests + 1u;
    for (int i = 0; i < 3; ++i) {
        if (!link_tx_lock()) return;
        mavlink_msg_command_long_pack(g_link_sysid, g_link_compid, &s_tx_msg, 1, 1,
                                      MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                      static_cast<float>(kRateMsgId[i]),
                                      1000000.0f / static_cast<float>(kRateWantHz[i]),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        (void)link_send_locked(&s_tx_msg);                     // failure is counted in g_link_tx_fail
    }
}

static void link_rx_task(void* param) {
    (void)param;
    // Single RX task: keep large MAVLink structs in static BSS (saves ~650 B stack!)
    static mavlink_message_t rx_msg;
    static mavlink_status_t  rx_status;
    static link_rx_msg_t     item;
    memset(&rx_status, 0, sizeof(rx_status));

    printf("[link] RX task started\r\n");

    s_rate_win_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    s_rate_req_ms = s_rate_win_ms - kRateRequestMs;
    for (int i = 0; i < 3; ++i) { s_rate_cnt[i] = 0; s_rate_hz_x10[i] = 0; }
    s_unw_n = 0; s_unw_next = 0;

    while (g_link_running) {
        uint8_t buf[256];
        link_rate_tick((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
        int n = sentai_uart_serial_read(buf, sizeof(buf), 50);
        if (n < 0) {
            // Avoid 100% CPU busy-spin if UART was closed or switched (COM-C1).
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (n == 0) continue;
        s_rx_bytes = s_rx_bytes + (uint32_t)n;

        for (int i = 0; i < n; i++) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &rx_msg, &rx_status)) {
                // Got a complete, CRC-valid message
                if (g_link_debug >= 1) {
                    printf("[link] RX msgid=%lu sysid=%u compid=%u seq=%u len=%u\r\n",
                           (unsigned long)rx_msg.msgid, rx_msg.sysid,
                           rx_msg.compid, rx_msg.seq, rx_msg.len);
                }
                memcpy(&item.msg, &rx_msg, sizeof(mavlink_message_t));
                uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
                if (rx_msg.sysid == 255) {
                    taskENTER_CRITICAL();
                    s_px4_pose.gcs_rx_ms = now_ms;
                    taskEXIT_CRITICAL();
                }
                // Update native C++ PX4 pose & event cache directly in RX task (zero MicroPython overhead)
                bool drop_for_py = false;
                if (rx_msg.sysid == 1 && rx_msg.compid == 1) {
                    if (s_px4_seq_valid) s_px4_lost = s_px4_lost + (uint8_t)(rx_msg.seq - s_px4_seq - 1u);
                    s_px4_seq = rx_msg.seq;
                    s_px4_seq_valid = true;
                    s_px4_frames = s_px4_frames + 1u;
                    link_note_unwanted(rx_msg.msgid);
                }
                if (rx_msg.compid == 1) {
                    if (rx_msg.msgid == MAVLINK_MSG_ID_ATTITUDE) {
                        mavlink_attitude_t att;
                        mavlink_msg_attitude_decode(&rx_msg, &att);
                        taskENTER_CRITICAL();
                        s_px4_pose.roll = att.roll;
                        s_px4_pose.pitch = att.pitch;
                        s_px4_pose.yaw = att.yaw;
                        s_px4_pose.have_att = 1;
                        taskEXIT_CRITICAL();
                        link_rate_note(0, now_ms);
                        if (s_rx_filter_telem) drop_for_py = true;
                    } else if (rx_msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                        mavlink_local_position_ned_t lp;
                        mavlink_msg_local_position_ned_decode(&rx_msg, &lp);
                        taskENTER_CRITICAL();
                        s_px4_pose.x = lp.x; s_px4_pose.y = lp.y; s_px4_pose.z = lp.z;
                        s_px4_pose.vx = lp.vx; s_px4_pose.vy = lp.vy; s_px4_pose.vz = lp.vz;
                        s_px4_pose.t_ms = now_ms;
                        s_px4_pose.have_lpos = 1;
                        if (!s_px4_pose.home_set && s_px4_pose.have_gpos) {
                            float ra = (s_px4_pose.rel_alt > 0.0f) ? s_px4_pose.rel_alt : 0.0f;
                            s_px4_pose.home_x = lp.x;
                            s_px4_pose.home_y = lp.y;
                            s_px4_pose.home_z = lp.z + ra;
                            s_px4_pose.home_set = 1;
                        }
                        taskEXIT_CRITICAL();
                        link_rate_note(1, now_ms);
                        if (s_rx_filter_telem) drop_for_py = true;
                    } else if (rx_msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
                        mavlink_global_position_int_t gp;
                        mavlink_msg_global_position_int_decode(&rx_msg, &gp);
                        taskENTER_CRITICAL();
                        s_px4_pose.amsl = gp.alt / 1000.0f;
                        s_px4_pose.rel_alt = gp.relative_alt / 1000.0f;
                        s_px4_pose.have_gpos = 1;
                        taskEXIT_CRITICAL();
                        link_rate_note(2, now_ms);
                        if (s_rx_filter_telem) drop_for_py = true;
                    } else if (rx_msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                        mavlink_heartbeat_t hb;
                        mavlink_msg_heartbeat_decode(&rx_msg, &hb);
                        __atomic_store_n(&s_px4_base_mode, hb.base_mode, __ATOMIC_RELAXED);
                        __atomic_store_n(&s_px4_hil_state,
                                         (hb.base_mode & MAV_MODE_FLAG_HIL_ENABLED) ? 1 : 0,
                                         __ATOMIC_RELEASE);
                        if (s_rx_filter_telem) drop_for_py = true;
                    } else if (rx_msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
                        mavlink_statustext_t st;
                        mavlink_msg_statustext_decode(&rx_msg, &st);
                        char tbuf[51];
                        memcpy(tbuf, st.text, 50);
                        tbuf[50] = '\0';
                        if (str_contains_ci(tbuf, "disarm")) {
                            taskENTER_CRITICAL();
                            s_px4_pose.disarmed_ms = now_ms;
                            taskEXIT_CRITICAL();
                        } else if (str_contains_ci(tbuf, "landing detected")) {
                            taskENTER_CRITICAL();
                            s_px4_pose.landed_ms = now_ms;
                            taskEXIT_CRITICAL();
                        }
                        if (s_rx_filter_telem) drop_for_py = true;
                    } else if (s_rx_filter_telem && rx_msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG) {
                        // Drop PX4 heartbeat / misc high-rate telemetry when RX filter active
                        drop_for_py = true;
                    }
                } else if (rx_msg.compid == 191 && s_rx_filter_telem) {
                    drop_for_py = true;
                }
                if (drop_for_py) {
                    g_link_rx_ok++;
                    sentai_health_success(SUBSYS_LINK);
                    continue;
                }
                // P2 FIX: Check queue send result
                if (xQueueSend(g_link_rx_queue, &item, 0) == pdTRUE) {
                    g_link_rx_ok++;
                    sentai_health_success(SUBSYS_LINK);
                } else {
                    g_link_rx_dropped++;
                    sentai_health_fail(SUBSYS_LINK);
                }
            }
        }
    }

    printf("[link] RX task stopped\r\n");
    g_link_task_active = 0;
    if (g_link_exit_sem) xSemaphoreGive(g_link_exit_sem);
    vTaskDelete(nullptr);
}

// ===================== Public API =====================

extern "C" int sentai_link_init(uint32_t baudrate, uint8_t sysid, uint8_t compid) {
    if (g_link_running) return 0;  // already running
    if (g_link_task_active) {
        printf("[link] previous RX task still active\r\n");
        return -5;
    }

    // Claim centralized LPUART6 ownership before touching baudrate/UART (COM-C1).
    if (sentai_uart_claim(kUartOwnerLink) != 0) {
        printf("[link] UART busy (owner=%d)\r\n", sentai_uart_owner());
        return -4;
    }

    g_link_baudrate = (baudrate > 0) ? baudrate : 115200u;
    g_link_sysid = sysid;
    g_link_compid = compid;

    // Set baudrate if non-default
    if (baudrate != 115200 && baudrate > 0) {
        sentai_uart_set_baudrate(baudrate);
    }

    // Open UART
    if (!sentai_uart_serial_open()) {
        printf("[link] UART open failed\r\n");
        sentai_uart_restore_baudrate();
        sentai_uart_release(kUartOwnerLink);
        return -1;
    }

    // Persistent static queue, mutexes, and exit semaphore (COM-C2).
    link_ensure_primitives();
    if (!g_link_rx_queue || !g_link_tx_mutex || !g_link_vision_mutex || !g_link_exit_sem) {
        printf("[link] queue/mutex create failed\r\n");
        sentai_uart_restore_baudrate();
        sentai_uart_serial_close();
        sentai_uart_release(kUartOwnerLink);
        return -2;
    }

    xQueueReset(g_link_rx_queue);
    while (xSemaphoreTake(g_link_exit_sem, 0) == pdTRUE) {}

    g_link_running = 1;
    g_link_task_active = 1;
    g_link_vision_msg_id = (uint16_t)(xTaskGetTickCount() & 0xFFFF);

    // Create static RX task (priority just above idle, 6 KB stack in .sdram_bss)
    g_link_rx_task = xTaskCreateStatic(link_rx_task, "link_rx", kLinkRxStackWords,
                                       nullptr, tskIDLE_PRIORITY + 2,
                                       s_link_rx_stack, &s_link_rx_tcb);
    if (!g_link_rx_task) {
        printf("[link] task create failed\r\n");
        g_link_running = 0;
        g_link_task_active = 0;
        sentai_uart_restore_baudrate();
        sentai_uart_serial_close();
        sentai_uart_release(kUartOwnerLink);
        return -3;
    }

    printf("[link] initialized at %lu baud, sysid=%u compid=%u\r\n",
           (unsigned long)baudrate, sysid, compid);
    return 0;
}

extern "C" int sentai_link_stop(void) {
    if (!g_link_running && !g_link_task_active) {
        if (sentai_uart_owner() == kUartOwnerLink) {
            sentai_uart_restore_baudrate();
            sentai_uart_serial_close();
            sentai_uart_release(kUartOwnerLink);
        }
        return 0;
    }

    g_link_running = 0;

    // Bounded join via persistent static binary semaphore (COM-C2).
    if (g_link_task_active && g_link_exit_sem) {
        if (xSemaphoreTake(g_link_exit_sem, pdMS_TO_TICKS(1000)) != pdTRUE &&
            g_link_task_active) {
            printf("[link] RX task join timeout\r\n");
            return -1;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    g_link_rx_task = nullptr;

    // Drain any in-flight UART TX under g_link_tx_mutex before closing/releasing UART.
    bool tx_locked = false;
    if (g_link_tx_mutex) {
        tx_locked = (xSemaphoreTake(g_link_tx_mutex, pdMS_TO_TICKS(500)) == pdTRUE);
    }

    // Reset queue without deleting (persistent primitives avoid UAF).
    if (g_link_rx_queue) xQueueReset(g_link_rx_queue);

    sentai_uart_restore_baudrate();
    sentai_uart_serial_close();
    sentai_uart_release(kUartOwnerLink);

    if (tx_locked) {
        xSemaphoreGive(g_link_tx_mutex);
    }

    printf("[link] stopped\r\n");
    return 0;
}

extern "C" int sentai_link_is_running(void) {
    return g_link_running;
}

extern "C" void sentai_link_get_params(uint32_t* baud, uint8_t* sysid, uint8_t* compid, int* debug) {
    if (baud)   *baud   = g_link_baudrate;
    if (sysid)  *sysid  = g_link_sysid;
    if (compid) *compid = g_link_compid;
    if (debug)  *debug  = g_link_debug;
}

extern "C" int sentai_link_available(void) {
    if (!g_link_rx_queue) return 0;
    return (int)uxQueueMessagesWaiting(g_link_rx_queue);
}

extern "C" int sentai_link_receive(link_rx_msg_t* msg) {
    if (!g_link_rx_queue || !msg) return 0;
    return (xQueueReceive(g_link_rx_queue, msg, 0) == pdTRUE) ? 1 : 0;
}

extern "C" int sentai_link_receive_wait(link_rx_msg_t* msg, int timeout_ms) {
    if (!g_link_rx_queue || !msg) return 0;
    // Guard against negative timeout_ms causing unintentional portMAX_DELAY (COM-H1(c)).
    if (timeout_ms <= 0) {
        return (xQueueReceive(g_link_rx_queue, msg, 0) == pdTRUE) ? 1 : 0;
    }
    if (timeout_ms > 60000) timeout_ms = 60000;
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    return (xQueueReceive(g_link_rx_queue, msg, ticks) == pdTRUE) ? 1 : 0;
}

// ===================== TX: Heartbeat =====================
extern "C" int sentai_link_send_heartbeat(uint8_t type) {
    if (!g_link_running) return -1;
    if (!link_tx_lock()) return -3;
    mavlink_msg_heartbeat_pack(
        g_link_sysid, g_link_compid, &s_tx_msg,
        type,                               // MAV_TYPE
        MAV_AUTOPILOT_INVALID,              // not a flight controller
        0,                                  // base_mode
        0,                                  // custom_mode
        MAV_STATE_ACTIVE                    // system_status
    );
    return link_send_locked(&s_tx_msg);
}

// ===================== TX: StatusText (single) =====================
extern "C" int sentai_link_send_statustext(uint8_t severity, const char* text) {
    if (!g_link_running) return -1;
    if (!text) return -2;

    char padded[50];
    memset(padded, 0, sizeof(padded));
    size_t len = strlen(text);
    if (len > sizeof(padded)) len = sizeof(padded);
    memcpy(padded, text, len);

    if (!link_tx_lock()) return -3;
    mavlink_msg_statustext_pack(
        g_link_sysid, g_link_compid, &s_tx_msg,
        severity,
        padded,
        0,      // id=0 means single message (not chunked)
        0       // chunk_seq=0
    );
    return link_send_locked(&s_tx_msg);
}

// ===================== TX: Chunked STATUSTEXT with base64 payload =====================
// Static base64 buffer in .sdram_bss (guarded by g_link_vision_mutex; zero steady-state heap).
static constexpr int kTxB64Max = ((visionmesh_VisionMessage_size + 2) / 3) * 4 + 1;
static char s_tx_b64[kTxB64Max] __attribute__((section(".sdram_bss"), aligned(4)));

// Sends base64 data split into 50-char STATUSTEXT chunks with id + chunk_seq.
// Must be called with g_link_vision_mutex HELD.
static int link_send_base64_chunks_locked(const uint8_t* data, int data_len, uint8_t severity) {
    if (!data || data_len <= 0 || data_len > (int)visionmesh_VisionMessage_size) {
        return -2;
    }

    int b64_len = base64_encode(data, data_len, s_tx_b64, kTxB64Max);

    uint16_t msg_id = g_link_vision_msg_id++;
    int chunk_seq = 0;
    int offset = 0;

    while (offset < b64_len) {
        if (!g_link_running) return -1;
        if (chunk_seq > 255) return -2;

        int remain = b64_len - offset;
        int chunk_len = (remain > 50) ? 50 : remain;

        // Build a 50-char text buffer (null-padded)
        char text[50];
        memset(text, 0, sizeof(text));
        memcpy(text, s_tx_b64 + offset, chunk_len);

        if (!link_tx_lock()) {
            return -3;
        }
        mavlink_msg_statustext_pack(
            g_link_sysid, g_link_compid, &s_tx_msg,
            severity,
            text,
            msg_id,
            (uint8_t)chunk_seq
        );

        int rc = link_send_locked(&s_tx_msg);
        if (rc != 0) {
            return rc;
        }

        offset += chunk_len;
        chunk_seq++;

        // Small delay between chunks to avoid overwhelming the receiver
        if (offset < b64_len) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    return 0;
}

// Per-transport pose/config tracking state (guarded by g_link_vision_mutex)
static VisionTxState g_link_tx_state = VISION_TX_STATE_INIT;

// Encode VisionMessage and send as base64 STATUSTEXT chunks.
// Must be called with g_link_vision_mutex HELD.
static int link_encode_and_send_locked(const visionmesh_VisionMessage* vision, uint8_t severity) {
    uint8_t pb_buf[visionmesh_VisionMessage_size];
    pb_ostream_t stream = pb_ostream_from_buffer(pb_buf, sizeof(pb_buf));
    if (!pb_encode(&stream, visionmesh_VisionMessage_fields, vision)) {
        printf("[link] pb_encode VisionMessage failed: %s\r\n", PB_GET_ERROR(&stream));
        return -2;
    }
    return link_send_base64_chunks_locked(pb_buf, (int)stream.bytes_written, severity);
}

// ===================== TX: VisionMessage (NewDetection) as base64 chunks =====================
extern "C" int sentai_link_send_vision(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t class_id,
    int32_t gx_cm, int32_t gy_cm, int16_t width_cm,
    uint8_t severity)
{
    if (!g_link_running) return -1;
    if (!g_link_vision_mutex ||
        xSemaphoreTake(g_link_vision_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        return -3;
    }

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_link_tx_state);
    vision_fill_new_detection(&vision, x, y, w, h, conf, class_id,
                              gx_cm, gy_cm, width_cm);

    int rc = link_encode_and_send_locked(&vision, severity);
    xSemaphoreGive(g_link_vision_mutex);
    return rc;
}

// ===================== TX: VisionMessage (UpdateDetection) as base64 chunks =====================
extern "C" int sentai_link_send_vision_update(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t age,
    int32_t gx_cm, int32_t gy_cm,
    uint8_t severity)
{
    if (!g_link_running) return -1;
    if (!g_link_vision_mutex ||
        xSemaphoreTake(g_link_vision_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        return -3;
    }

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_link_tx_state);
    vision_fill_update(&vision, x, y, w, h, conf, age, gx_cm, gy_cm);

    int rc = link_encode_and_send_locked(&vision, severity);
    xSemaphoreGive(g_link_vision_mutex);
    return rc;
}

// ===================== TX: VisionMessage (DeleteDetection) as base64 chunks =====================
extern "C" int sentai_link_send_vision_delete(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint32_t reason, uint32_t age, uint32_t total_hits,
    int32_t last_gx_cm, int32_t last_gy_cm,
    uint8_t severity)
{
    if (!g_link_running) return -1;
    if (!g_link_vision_mutex ||
        xSemaphoreTake(g_link_vision_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        return -3;
    }

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_link_tx_state);
    vision_fill_delete(&vision, reason, age, total_hits, last_gx_cm, last_gy_cm);

    int rc = link_encode_and_send_locked(&vision, severity);
    xSemaphoreGive(g_link_vision_mutex);
    return rc;
}

// ===================== TX: COMMAND_LONG =====================
extern "C" int sentai_link_send_command_long(
    uint8_t target_sys, uint8_t target_comp,
    uint16_t command, uint8_t confirmation,
    float param1, float param2, float param3, float param4,
    float param5, float param6, float param7)
{
    if (!g_link_running) return -1;

    // EXP-s288: no arming and no take-off on a slow or stale pose stream (disarm is always allowed).
    const bool starts_flight = (command == MAV_CMD_COMPONENT_ARM_DISARM && param1 > 0.5f) ||
                               command == MAV_CMD_NAV_TAKEOFF;
    if (starts_flight && !link_rates_ok((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS))) {
        printf("[link] REFUSED cmd %u: pose stream att %lu.%lu lpos %lu.%lu gpos %lu.%lu Hz\r\n", command,
               (unsigned long)(s_rate_hz_x10[0] / 10u), (unsigned long)(s_rate_hz_x10[0] % 10u),
               (unsigned long)(s_rate_hz_x10[1] / 10u), (unsigned long)(s_rate_hz_x10[1] % 10u),
               (unsigned long)(s_rate_hz_x10[2] / 10u), (unsigned long)(s_rate_hz_x10[2] % 10u));
        return -6;
    }

    if (!link_tx_lock()) return -3;
    mavlink_msg_command_long_pack(
        g_link_sysid, g_link_compid, &s_tx_msg,
        target_sys, target_comp,
        command, confirmation,
        param1, param2, param3, param4, param5, param6, param7
    );
    return link_send_locked(&s_tx_msg);
}

// ===================== TX: OBSTACLE_DISTANCE =====================
static constexpr int kObstacleBins = 72;
static constexpr float kRadToDeg = 57.2957795f;

static float wrap_deg_360(float a) {
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}

static uint16_t obstacle_no_obstacle_value(uint16_t max_distance_cm) {
    return (max_distance_cm < (uint16_t)(UINT16_MAX - 1u))
        ? (uint16_t)(max_distance_cm + 1u)
        : (uint16_t)UINT16_MAX;
}

static void obstacle_bins_reset(uint16_t* bins, uint16_t max_distance_cm) {
    const uint16_t no_obstacle = obstacle_no_obstacle_value(max_distance_cm);
    for (int i = 0; i < kObstacleBins; ++i) bins[i] = no_obstacle;
}

static void obstacle_add_point(uint16_t* bins,
                               int32_t x_cm,
                               int32_t y_cm,
                               uint16_t radius_cm,
                               uint16_t min_distance_cm,
                               uint16_t max_distance_cm,
                               float increment_deg,
                               float angle_offset_deg) {
    if (!bins || increment_deg <= 0.0f || max_distance_cm < min_distance_cm) return;

    const float fx = (float)x_cm;
    const float fy = (float)y_cm;
    const float dist_center = sqrtf(fx * fx + fy * fy);
    float dist_edge = dist_center - (float)radius_cm;
    if (dist_edge < 0.0f) dist_edge = 0.0f;
    if (dist_edge > (float)max_distance_cm) return;
    if (dist_edge < (float)min_distance_cm) dist_edge = (float)min_distance_cm;

    // Tracker/projected coords convention: +x right, +y forward.
    // OBSTACLE_DISTANCE angle 0 is forward and positive is clockwise.
    const float angle_center_deg = atan2f(fx, fy) * kRadToDeg;
    const float rel_center_deg = wrap_deg_360(angle_center_deg - angle_offset_deg);
    const uint16_t d_cm = (uint16_t)(dist_edge + 0.5f);

    // Compute angular half-span: asin(r/d) so the full circle footprint is covered.
    float half_span_deg = 0.0f;
    if (radius_cm > 0 && dist_center > 0.0f) {
        const float sin_span = (float)radius_cm / dist_center;
        half_span_deg = (sin_span >= 1.0f) ? 90.0f : (asinf(sin_span) * kRadToDeg);
    }

    // Paint every bin within [rel_center - half_span, rel_center + half_span].
    int n_bins = (int)ceilf((2.0f * half_span_deg) / increment_deg) + 1;
    if (n_bins > kObstacleBins) n_bins = kObstacleBins;
    for (int k = 0; k < n_bins; ++k) {
        const float deg = wrap_deg_360((rel_center_deg - half_span_deg) + k * increment_deg);
        int bin = (int)floorf(deg / increment_deg);
        if (bin < 0) bin = 0;
        if (bin >= kObstacleBins) continue;
        if (d_cm < bins[bin]) bins[bin] = d_cm;
    }
}

extern "C" int sentai_link_send_obstacle_distance(
    const uint16_t* distances_cm,
    uint8_t increment_deg,
    uint16_t min_distance_cm,
    uint16_t max_distance_cm,
    float increment_f_deg,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame)
{
    if (!g_link_running) return -1;
    if (!distances_cm) return -2;
    if (max_distance_cm < min_distance_cm) return -3;

    if (increment_deg == 0 && increment_f_deg == 0.0f) increment_deg = 5;
    if (increment_f_deg == 0.0f) increment_f_deg = (float)increment_deg;

    if (!link_tx_lock()) return -3;
    const uint64_t now_usec = coralmicro::TimerMicros();
    mavlink_msg_obstacle_distance_pack(
        g_link_sysid, g_link_compid, &s_tx_msg,
        now_usec,
        sensor_type,
        distances_cm,
        increment_deg,
        min_distance_cm,
        max_distance_cm,
        increment_f_deg,
        angle_offset_deg,
        frame);
    return link_send_locked(&s_tx_msg);
}

extern "C" int sentai_link_send_obstacles_from_tracker(
    uint16_t max_distance_cm,
    uint16_t min_distance_cm,
    float horizontal_fov_deg,
    uint8_t increment_deg,
    uint8_t include_lost,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame)
{
    if (!g_link_running) return -1;
    if (max_distance_cm < min_distance_cm) return -2;

    uint16_t bins[kObstacleBins];
    obstacle_bins_reset(bins, max_distance_cm);

    TrackedObject tracks[TRACKER_MAX_TRACKS];
    const int n = sentai_tracker_get_tracks(tracks, TRACKER_MAX_TRACKS);
    float increment = (increment_deg > 0) ? (float)increment_deg : 5.0f;
    const int use_fov = (horizontal_fov_deg > 0.0f && horizontal_fov_deg < 360.0f);
    const float half_fov = horizontal_fov_deg * 0.5f;

    for (int i = 0; i < n; ++i) {
        const TrackedObject* t = &tracks[i];
        if (!include_lost && t->state == TRACK_LOST) continue;

        // No pose/projection configured: skip invalid origin placeholder.
        if (t->gx_cm == 0 && t->gy_cm == 0 && t->dist_cm == 0 && t->width_cm == 0) continue;

        const float angle_deg = atan2f((float)t->gx_cm, (float)t->gy_cm) * kRadToDeg;
        // angle_deg is already in [-180,180] from atan2f; no wrap needed for FOV check.
        if (use_fov && fabsf(angle_deg) > half_fov) continue;

        const uint16_t radius_cm = (t->width_cm > 0) ? (uint16_t)(t->width_cm / 2) : 0;
        obstacle_add_point(bins, t->gx_cm, t->gy_cm, radius_cm,
                           min_distance_cm, max_distance_cm,
                           increment, angle_offset_deg);
    }

    return sentai_link_send_obstacle_distance(
        bins,
        increment_deg,
        min_distance_cm,
        max_distance_cm,
        increment,
        angle_offset_deg,
        sensor_type,
        frame);
}

extern "C" int sentai_link_send_obstacles_from_points(
    const int32_t* points_xy_cm,
    const uint16_t* radii_cm,
    int count,
    uint16_t max_distance_cm,
    uint16_t min_distance_cm,
    uint8_t increment_deg,
    float angle_offset_deg,
    uint8_t sensor_type,
    uint8_t frame)
{
    if (!g_link_running) return -1;
    if (!points_xy_cm || count < 0) return -2;
    if (max_distance_cm < min_distance_cm) return -3;

    uint16_t bins[kObstacleBins];
    obstacle_bins_reset(bins, max_distance_cm);
    float increment = (increment_deg > 0) ? (float)increment_deg : 5.0f;

    for (int i = 0; i < count; ++i) {
        const int32_t x_cm = points_xy_cm[i * 2 + 0];
        const int32_t y_cm = points_xy_cm[i * 2 + 1];
        const uint16_t radius_cm = radii_cm ? radii_cm[i] : 0;
        obstacle_add_point(bins, x_cm, y_cm, radius_cm,
                           min_distance_cm, max_distance_cm,
                           increment, angle_offset_deg);
    }

    return sentai_link_send_obstacle_distance(
        bins,
        increment_deg,
        min_distance_cm,
        max_distance_cm,
        increment,
        angle_offset_deg,
        sensor_type,
        frame);
}

// ===================== TX: SET_POSITION_TARGET_LOCAL_NED (msgid 84) =====================
extern "C" int sentai_link_send_position_target_local_ned(
    uint8_t target_sys, uint8_t target_comp,
    uint8_t coord_frame, uint16_t type_mask,
    float x, float y, float z,
    float vx, float vy, float vz,
    float yaw, float yaw_rate)
{
    if (!g_link_running) return -1;

    if (!link_tx_lock()) return -3;
    const uint32_t time_boot_ms = (uint32_t)coralmicro::TimerMillis();
    mavlink_msg_set_position_target_local_ned_pack(
        g_link_sysid, g_link_compid, &s_tx_msg,
        time_boot_ms,
        target_sys, target_comp,
        coord_frame, type_mask,
        x, y, z,
        vx, vy, vz,
        0.0f, 0.0f, 0.0f,  // afx, afy, afz
        yaw, yaw_rate);
    return link_send_locked(&s_tx_msg);
}

// ===================== Debug level =====================
extern "C" void sentai_link_set_debug(int level) {
    g_link_debug = level;
    printf("[link] debug=%d\r\n", level);
}

// ===================== Accessors for opaque link_rx_msg_t =====================
// Used by modsentai.c (C code) which cannot include mavlink.h directly.

extern "C" uint32_t sentai_link_rx_msgid(const link_rx_msg_t* m) {
    return m ? m->msg.msgid : 0u;
}

extern "C" uint8_t sentai_link_rx_sysid(const link_rx_msg_t* m) {
    return m ? m->msg.sysid : 0u;
}

extern "C" uint8_t sentai_link_rx_compid(const link_rx_msg_t* m) {
    return m ? m->msg.compid : 0u;
}

extern "C" uint8_t sentai_link_rx_seq(const link_rx_msg_t* m) {
    return m ? m->msg.seq : 0u;
}

extern "C" uint8_t sentai_link_rx_len(const link_rx_msg_t* m) {
    return m ? m->msg.len : 0u;
}

// ===================== Decode: LOCAL_POSITION_NED (msgid 32) =====================
// Returns native float values: position in metres, velocity in m/s.
extern "C" void sentai_link_rx_local_pos(
    const link_rx_msg_t* m,
    uint32_t* time_boot_ms,
    float* x, float* y, float* z,
    float* vx, float* vy, float* vz)
{
    if (!m) return;
    mavlink_local_position_ned_t pos;
    mavlink_msg_local_position_ned_decode(&m->msg, &pos);
    if (time_boot_ms) *time_boot_ms = pos.time_boot_ms;
    if (x)  *x  = pos.x;
    if (y)  *y  = pos.y;
    if (z)  *z  = pos.z;
    if (vx) *vx = pos.vx;
    if (vy) *vy = pos.vy;
    if (vz) *vz = pos.vz;
}

// ===================== Decode: GLOBAL_POSITION_INT (msgid 33) =====================
// Already integer in MAVLink: lat/lon in degE7, alt in mm, vx/vy/vz in cm/s, hdg in cdeg.
#include <standard/mavlink_msg_global_position_int.h>

extern "C" void sentai_link_rx_global_pos(
    const link_rx_msg_t* m,
    uint32_t* time_boot_ms,
    int32_t* lat, int32_t* lon, int32_t* alt, int32_t* relative_alt,
    int16_t* vx, int16_t* vy, int16_t* vz, uint16_t* hdg)
{
    if (!m) return;
    mavlink_global_position_int_t gpos;
    mavlink_msg_global_position_int_decode(&m->msg, &gpos);
    if (time_boot_ms)  *time_boot_ms  = gpos.time_boot_ms;
    if (lat)           *lat           = gpos.lat;
    if (lon)           *lon           = gpos.lon;
    if (alt)           *alt           = gpos.alt;
    if (relative_alt)  *relative_alt  = gpos.relative_alt;
    if (vx)            *vx            = gpos.vx;
    if (vy)            *vy            = gpos.vy;
    if (vz)            *vz            = gpos.vz;
    if (hdg)           *hdg           = gpos.hdg;
}

// ===================== Decode: STATUSTEXT (msgid 253) =====================
extern "C" void sentai_link_rx_statustext(
    const link_rx_msg_t* m,
    uint8_t* severity,
    char text_out[51],
    uint16_t* id,
    uint8_t* chunk_seq)
{
    if (!m) return;
    mavlink_statustext_t st;
    mavlink_msg_statustext_decode(&m->msg, &st);
    if (severity)  *severity  = st.severity;
    if (id)        *id        = st.id;
    if (chunk_seq) *chunk_seq = st.chunk_seq;
    if (text_out) {
        memcpy(text_out, st.text, 50);
        text_out[50] = '\0';
    }
}

// ===================== Decode: COMMAND_LONG (msgid 76) =====================
extern "C" void sentai_link_rx_command_long(
    const link_rx_msg_t* m,
    uint8_t* target_sys, uint8_t* target_comp,
    uint16_t* command, uint8_t* confirmation,
    float* p1, float* p2, float* p3, float* p4,
    float* p5, float* p6, float* p7)
{
    if (!m) return;
    mavlink_command_long_t cmd;
    mavlink_msg_command_long_decode(&m->msg, &cmd);
    if (target_sys)   *target_sys   = cmd.target_system;
    if (target_comp)  *target_comp  = cmd.target_component;
    if (command)      *command      = cmd.command;
    if (confirmation) *confirmation = cmd.confirmation;
    if (p1) *p1 = cmd.param1;
    if (p2) *p2 = cmd.param2;
    if (p3) *p3 = cmd.param3;
    if (p4) *p4 = cmd.param4;
    if (p5) *p5 = cmd.param5;
    if (p6) *p6 = cmd.param6;
    if (p7) *p7 = cmd.param7;
}

// ===================== Decode: ATTITUDE (msgid 30) =====================
extern "C" void sentai_link_rx_attitude(
    const link_rx_msg_t* m,
    uint32_t* time_boot_ms,
    float* roll, float* pitch, float* yaw,
    float* rollspeed, float* pitchspeed, float* yawspeed)
{
    if (!m) return;
    mavlink_attitude_t att;
    mavlink_msg_attitude_decode(&m->msg, &att);
    if (time_boot_ms) *time_boot_ms = att.time_boot_ms;
    if (roll)         *roll         = att.roll;
    if (pitch)        *pitch        = att.pitch;
    if (yaw)          *yaw          = att.yaw;
    if (rollspeed)    *rollspeed    = att.rollspeed;
    if (pitchspeed)   *pitchspeed   = att.pitchspeed;
    if (yawspeed)     *yawspeed     = att.yawspeed;
}

extern "C" int sentai_link_get_pose(sentai_link_pose_t* out) {
    if (!out) return 0;
    taskENTER_CRITICAL();
    *out = s_px4_pose;
    taskEXIT_CRITICAL();
    return (out->have_lpos && out->have_att) ? 1 : 0;
}

extern "C" int sentai_link_is_hil(void) {
    return __atomic_load_n(&s_px4_hil_state, __ATOMIC_ACQUIRE);
}

// out[0..2] = rate x10 (ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT), out[3..5] = age of the newest
// message in ms, out[6] = request rounds sent to PX4.  Returns 1 when arming is allowed.
extern "C" int sentai_link_get_rates(uint32_t* out7) {
    const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (out7) {
        for (int i = 0; i < 3; ++i) {
            out7[i] = s_rate_hz_x10[i];
            const int32_t diff = (int32_t)(now_ms - s_rate_last_ms[i]);
            out7[3 + i] = (diff < 0) ? 0u : (uint32_t)diff;
        }
        out7[6] = s_rate_requests + (s_unw_cmds << 16);       // low 16 bits: rate requests, high: "off" commands
    }
    return (g_link_running && link_rates_ok(now_ms)) ? 1 : 0;
}

// out[0] = PX4 frames decoded, out[1] = PX4 frames lost (sequence gaps), out[2] = bytes read from the UART.
extern "C" void sentai_link_get_wire(uint32_t* out3) {
    if (!out3) return;
    out3[0] = s_px4_frames; out3[1] = s_px4_lost; out3[2] = s_rx_bytes;
}

extern "C" void sentai_link_anchor_home(void) {
    taskENTER_CRITICAL();
    if (s_px4_pose.have_lpos) {
        s_px4_pose.home_x = s_px4_pose.x;
        s_px4_pose.home_y = s_px4_pose.y;
        if (!s_px4_pose.home_set || (s_px4_pose.rel_alt > -2.0f && s_px4_pose.rel_alt < 2.0f)) {
            float ra = (s_px4_pose.rel_alt > 0.0f) ? s_px4_pose.rel_alt : 0.0f;
            s_px4_pose.home_z = s_px4_pose.z + ra;
            s_px4_pose.home_set = 1;
        }
    }
    taskEXIT_CRITICAL();
}

extern "C" void sentai_link_set_rx_filter(int enable) {
    s_rx_filter_telem = enable ? 1 : 0;
}
