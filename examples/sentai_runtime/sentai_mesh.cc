// Meshtastic mesh radio bridge — nanopb implementation
//
// Uses nanopb-generated C code from official Meshtastic .proto files
// and the VisionMessage custom proto for SentAI detection payloads.

#include "sentai_mesh.h"
#include "sentai_tracker.h"
#include "sentai_vision_common.h"
#include "sentai_error.h"
#include "libs/base/timer.h"
// #include "sentai_health.h"  // DISABLED: causing issues

#include <cstdio>
#include <cstring>
#include <cstdlib>

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/queue.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include <pb_encode.h>
#include <pb_decode.h>
#include "generated/meshtastic/mesh.pb.h"
#include "generated/meshtastic/portnums.pb.h"
#include "generated/visionmesh.pb.h"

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
}

static constexpr int kUartOwnerMesh = 3;

// ===================== Meshtastic framing constants =====================
static const uint8_t MESH_START1 = 0x94;
static const uint8_t MESH_START2 = 0xC3;
static const int     MESH_MAX_PAYLOAD = 512;

// ===================== Module state =====================
static volatile int  g_mesh_running = 0;
static volatile int  g_mesh_task_active = 0;
static TaskHandle_t  g_mesh_rx_task = nullptr;
// Persistent static RTOS primitives (COM-C2: never deleted, zero UAF)
static StaticQueue_t     s_mesh_text_queue_buf;
static uint8_t           s_mesh_text_queue_storage[MESH_RX_QUEUE_DEPTH * sizeof(mesh_rx_msg_t)]
    __attribute__((section(".sdram_bss,\"aw\",%nobits @"), aligned(4)));
static QueueHandle_t     g_mesh_text_queue = nullptr;
static StaticSemaphore_t s_mesh_tx_mutex_buf;
static SemaphoreHandle_t g_mesh_tx_mutex = nullptr;
static StaticSemaphore_t s_mesh_exit_sem_buf;
static SemaphoreHandle_t g_mesh_exit_sem = nullptr;
static uint32_t      g_mesh_my_node_num = 0;
static uint32_t      g_mesh_packet_id = 1;

static void mesh_ensure_primitives(void) {
    taskENTER_CRITICAL();
    if (!g_mesh_text_queue) {
        g_mesh_text_queue = xQueueCreateStatic(
            MESH_RX_QUEUE_DEPTH, sizeof(mesh_rx_msg_t),
            s_mesh_text_queue_storage, &s_mesh_text_queue_buf);
    }
    if (!g_mesh_tx_mutex) {
        g_mesh_tx_mutex = xSemaphoreCreateMutexStatic(&s_mesh_tx_mutex_buf);
    }
    if (!g_mesh_exit_sem) {
        g_mesh_exit_sem = xSemaphoreCreateBinaryStatic(&s_mesh_exit_sem_buf);
    }
    taskEXIT_CRITICAL();
}

// ===================== Health counters (P0 robustness) =====================
static volatile uint32_t g_mesh_tx_ok = 0;       // successful TX
static volatile uint32_t g_mesh_tx_fail = 0;     // TX errors (UART)
static volatile uint32_t g_mesh_tx_timeout = 0;  // mutex timeout (critical!)
static volatile uint32_t g_mesh_rx_ok = 0;       // messages received
static volatile uint32_t g_mesh_rx_dropped = 0;  // queue full drops

// Timeout for TX mutex (ms)
static const TickType_t kMeshTxMutexTimeout = pdMS_TO_TICKS(100);
static const int        kMeshTxRetries = 3;

// Per-transport pose/config tracking state (shared logic in sentai_vision_common.h)
static VisionTxState g_mesh_tx_state = VISION_TX_STATE_INIT;

extern "C" void sentai_mesh_set_pose(int32_t pitch_deg, int32_t roll_deg,
                                     uint32_t altitude_cm, uint32_t heading_deg) {
    // Proxy to tracker — vision_build_pose() reads from tracker at send time.
    sentai_tracker_set_imu((float)pitch_deg, (float)roll_deg);
    float lat = 0, lon = 0;
    sentai_tracker_get_pose(NULL, NULL, &lat, &lon, NULL, NULL);
    sentai_tracker_set_pose((int)altitude_cm, (int)heading_deg, lat, lon);
}

// ===================== Frame send (with mutex) =====================

// Send a framed Meshtastic serial packet: [0x94, 0xC3, len_msb, len_lsb, payload...]
// Returns: 0=OK, -1=invalid len, -2=UART fail, -3=mutex timeout
static int mesh_send_frame(const uint8_t* payload, int len) {
    if (len <= 0 || len > MESH_MAX_PAYLOAD) return -1;

    uint8_t header[4];
    header[0] = MESH_START1;
    header[1] = MESH_START2;
    header[2] = (uint8_t)((len >> 8) & 0xFF);
    header[3] = (uint8_t)(len & 0xFF);

    // P0 FIX: Timeout-based mutex acquire with retry (was portMAX_DELAY)
    for (int retry = 0; retry < kMeshTxRetries; retry++) {
        if (xSemaphoreTake(g_mesh_tx_mutex, kMeshTxMutexTimeout) == pdTRUE) {
            if (!g_mesh_running) {
                xSemaphoreGive(g_mesh_tx_mutex);
                return -1;
            }
            int n1 = sentai_uart_serial_write(header, 4);
            int n2 = sentai_uart_serial_write(payload, len);
            xSemaphoreGive(g_mesh_tx_mutex);

            if (n1 == 4 && n2 == len) {
                g_mesh_tx_ok++;
                // sentai_health_success(SUBSYS_MESH);  DISABLED
                return 0;
            } else {
                g_mesh_tx_fail++;
                // sentai_health_fail(SUBSYS_MESH);  DISABLED
                return -2;
            }
        }
    }

    // All retries exhausted
    g_mesh_tx_timeout++;
    // sentai_health_timeout(SUBSYS_MESH);  DISABLED
    return -3;
}

// ===================== ToRadio encode + send helpers =====================

// Encode a ToRadio containing a MeshPacket and send it framed.
// The MeshPacket.decoded (Data) must already be filled in.
static int mesh_send_toradio_packet(meshtastic_Data* data,
                                    uint32_t dest, uint8_t channel, bool want_ack) {
    meshtastic_ToRadio toRadio = meshtastic_ToRadio_init_default;
    toRadio.which_payload_variant = meshtastic_ToRadio_packet_tag;

    meshtastic_MeshPacket* pkt = &toRadio.packet;
    pkt->to = dest;
    pkt->channel = channel;
    pkt->want_ack = want_ack;
    pkt->id = g_mesh_packet_id++;
    pkt->which_payload_variant = meshtastic_MeshPacket_decoded_tag;
    memcpy(&pkt->decoded, data, sizeof(meshtastic_Data));

    // Encode with nanopb
    uint8_t buf[meshtastic_MeshPacket_size + 16];  // ToRadio envelope overhead
    pb_ostream_t stream = pb_ostream_from_buffer(buf, sizeof(buf));
    if (!pb_encode(&stream, meshtastic_ToRadio_fields, &toRadio)) {
        printf("[mesh] pb_encode ToRadio failed: %s\r\n", PB_GET_ERROR(&stream));
        return -3;
    }

    return mesh_send_frame(buf, (int)stream.bytes_written);
}

// Encode VisionMessage and send as PRIVATE_APP Meshtastic packet.
static int mesh_encode_and_send(const visionmesh_VisionMessage* vision,
                                uint32_t dest, uint8_t channel, int want_ack) {
    uint8_t vision_buf[visionmesh_VisionMessage_size];
    pb_ostream_t vstream = pb_ostream_from_buffer(vision_buf, sizeof(vision_buf));
    if (!pb_encode(&vstream, visionmesh_VisionMessage_fields, vision)) {
        printf("[mesh] encode VisionMessage failed: %s\r\n", PB_GET_ERROR(&vstream));
        return -2;
    }

    meshtastic_Data data = meshtastic_Data_init_default;
    data.portnum = meshtastic_PortNum_PRIVATE_APP;
    data.payload.size = (pb_size_t)vstream.bytes_written;
    memcpy(data.payload.bytes, vision_buf, vstream.bytes_written);

    return mesh_send_toradio_packet(&data, dest, channel, want_ack != 0);
}

// ===================== RX task: read frames, decode FromRadio =====================

// Read exactly `count` bytes from UART under a single total deadline (COM-C2).
// Returns number of bytes actually read.
static int uart_read_exact(uint8_t* buf, int count, int timeout_ms) {
    if (count <= 0) return 0;
    if (timeout_ms < 0) timeout_ms = 0;
    const uint64_t deadline_ms = coralmicro::TimerMillis() + (uint64_t)timeout_ms;
    int total = 0;
    while (total < count && g_mesh_running) {
        const uint64_t now_ms = coralmicro::TimerMillis();
        if (now_ms >= deadline_ms) break;
        int rem_ms = (int)(deadline_ms - now_ms);
        if (rem_ms > 50) rem_ms = 50;
        int n = sentai_uart_serial_read(buf + total, count - total, rem_ms);
        if (n < 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            break;
        }
        if (n == 0) continue;
        total += n;
    }
    return total;
}

// Process a decoded MeshPacket from a FromRadio message.
static void mesh_handle_packet(const meshtastic_MeshPacket* pkt) {
    // Only handle decoded (not encrypted) packets
    if (pkt->which_payload_variant != meshtastic_MeshPacket_decoded_tag) return;

    const meshtastic_Data* data = &pkt->decoded;

    if (data->portnum == meshtastic_PortNum_TEXT_MESSAGE_APP) {
        // Text message → queue to text queue
        if (data->payload.size > 0 && data->payload.size <= MESH_MAX_TEXT_LEN &&
            g_mesh_text_queue != nullptr) {
            mesh_rx_msg_t rx;
            rx.from = pkt->from;
            rx.to = pkt->to;
            rx.id = pkt->id;
            rx.rx_rssi = pkt->rx_rssi;
            rx.rx_snr = pkt->rx_snr;
            rx.channel = pkt->channel;
            rx.hop_limit = pkt->hop_limit;
            rx.text_len = (uint16_t)data->payload.size;
            memcpy(rx.text, data->payload.bytes, data->payload.size);
            rx.text[data->payload.size] = '\0';
            // P2 FIX: Check queue send result
            if (xQueueSend(g_mesh_text_queue, &rx, 0) == pdTRUE) {
                g_mesh_rx_ok++;
                // sentai_health_success(SUBSYS_MESH);  DISABLED
            } else {
                g_mesh_rx_dropped++;
                // sentai_health_fail(SUBSYS_MESH);  DISABLED
                if ((g_mesh_rx_dropped % 10) == 1) {  // rate-limit logs
                    SERR_LOG(SERR_MESH_RX_DROP, g_mesh_rx_dropped);
                }
            }
        }
    }
}

static void mesh_rx_task(void* param) {
    (void)param;
    uint8_t frame_buf[MESH_MAX_PAYLOAD];

    printf("[mesh] RX task started\r\n");

    while (g_mesh_running) {
        // Sync: find frame header 0x94 0xC3
        uint8_t b;
        int n = sentai_uart_serial_read(&b, 1, 50);
        if (n < 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (n == 0) continue;
        if (b != MESH_START1) continue;

        n = sentai_uart_serial_read(&b, 1, 50);
        if (n < 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (n == 0) continue;
        if (b != MESH_START2) continue;

        // Read 2-byte length
        uint8_t len_buf[2];
        if (uart_read_exact(len_buf, 2, 100) != 2) continue;
        int frame_len = ((int)len_buf[0] << 8) | len_buf[1];

        if (frame_len <= 0 || frame_len > MESH_MAX_PAYLOAD) {
            printf("[mesh] bad frame len %d\r\n", frame_len);
            continue;
        }

        // Read payload
        if (uart_read_exact(frame_buf, frame_len, 200) != frame_len) {
            printf("[mesh] short read, expected %d\r\n", frame_len);
            continue;
        }

        // Decode FromRadio
        meshtastic_FromRadio fromRadio = meshtastic_FromRadio_init_default;
        pb_istream_t stream = pb_istream_from_buffer(frame_buf, frame_len);
        if (!pb_decode(&stream, meshtastic_FromRadio_fields, &fromRadio)) {
            printf("[mesh] pb_decode FromRadio failed: %s\r\n", PB_GET_ERROR(&stream));
            continue;
        }

        switch (fromRadio.which_payload_variant) {
            case meshtastic_FromRadio_packet_tag:
                mesh_handle_packet(&fromRadio.packet);
                break;

            case meshtastic_FromRadio_my_info_tag:
                g_mesh_my_node_num = fromRadio.my_info.my_node_num;
                printf("[mesh] my_node_num = 0x%08lx\r\n",
                       (unsigned long)g_mesh_my_node_num);
                break;

            case meshtastic_FromRadio_config_complete_id_tag:
                printf("[mesh] config complete (id=%lu)\r\n",
                       (unsigned long)fromRadio.config_complete_id);
                break;

            case meshtastic_FromRadio_rebooted_tag:
                printf("[mesh] radio rebooted\r\n");
                break;

            default:
                // Ignore other FromRadio variants (config, channel, nodeInfo, etc.)
                break;
        }
    }

    printf("[mesh] RX task stopped\r\n");
    g_mesh_task_active = 0;
    if (g_mesh_exit_sem) xSemaphoreGive(g_mesh_exit_sem);
    vTaskDelete(nullptr);
}

// ===================== Public API =====================

static volatile uint32_t g_mesh_baudrate = 0;

extern "C" uint32_t sentai_mesh_get_baudrate(void) {
    return g_mesh_running ? g_mesh_baudrate : 0u;
}

extern "C" int sentai_mesh_init(uint32_t baudrate) {
    if (g_mesh_running) return 0;  // already running
    if (g_mesh_task_active) {
        printf("[mesh] previous RX task still active\r\n");
        return -5;
    }

    // Claim centralized LPUART6 ownership before touching baudrate/UART (COM-C1).
    if (sentai_uart_claim(kUartOwnerMesh) != 0) {
        printf("[mesh] UART busy (owner=%d)\r\n", sentai_uart_owner());
        return -4;
    }

    g_mesh_baudrate = (baudrate > 0) ? baudrate : 115200u;

    // Set baudrate if non-default
    if (baudrate != 115200 && baudrate > 0) {
        sentai_uart_set_baudrate(baudrate);
    }

    // Open UART
    if (!sentai_uart_serial_open()) {
        printf("[mesh] UART open failed\r\n");
        sentai_uart_restore_baudrate();
        sentai_uart_release(kUartOwnerMesh);
        return -1;
    }

    // Persistent static queue, mutex, and exit semaphore (COM-C2).
    mesh_ensure_primitives();
    if (!g_mesh_text_queue || !g_mesh_tx_mutex || !g_mesh_exit_sem) {
        printf("[mesh] queue/mutex create failed\r\n");
        sentai_uart_restore_baudrate();
        sentai_uart_serial_close();
        sentai_uart_release(kUartOwnerMesh);
        return -2;
    }

    xQueueReset(g_mesh_text_queue);
    while (xSemaphoreTake(g_mesh_exit_sem, 0) == pdTRUE) {}

    g_mesh_running = 1;
    g_mesh_task_active = 1;
    g_mesh_packet_id = (uint32_t)(xTaskGetTickCount() & 0xFFFF) | 0x10000;

    // Create RX task (priority just above idle, 4 KB stack)
    BaseType_t rc = xTaskCreate(mesh_rx_task, "mesh_rx", 4096 / sizeof(StackType_t),
                                nullptr, tskIDLE_PRIORITY + 2, &g_mesh_rx_task);
    if (rc != pdPASS) {
        printf("[mesh] task create failed\r\n");
        g_mesh_running = 0;
        g_mesh_task_active = 0;
        sentai_uart_restore_baudrate();
        sentai_uart_serial_close();
        sentai_uart_release(kUartOwnerMesh);
        return -3;
    }

    printf("[mesh] initialized at %lu baud\r\n", (unsigned long)baudrate);
    return 0;
}

extern "C" int sentai_mesh_stop(void) {
    if (!g_mesh_running && !g_mesh_task_active) {
        if (sentai_uart_owner() == kUartOwnerMesh) {
            sentai_uart_restore_baudrate();
            sentai_uart_serial_close();
            sentai_uart_release(kUartOwnerMesh);
        }
        return 0;
    }

    g_mesh_running = 0;
    // Bounded join via persistent static binary semaphore (COM-C2).
    if (g_mesh_task_active && g_mesh_exit_sem) {
        if (xSemaphoreTake(g_mesh_exit_sem, pdMS_TO_TICKS(1000)) != pdTRUE &&
            g_mesh_task_active) {
            printf("[mesh] RX task join timeout\r\n");
            return -1;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    g_mesh_rx_task = nullptr;

    if (g_mesh_text_queue) xQueueReset(g_mesh_text_queue);

    // Serialize UART6 teardown with any in-flight mesh_send_frame() (500 ms bound).
    bool locked = (g_mesh_tx_mutex != nullptr) &&
                  (xSemaphoreTake(g_mesh_tx_mutex, pdMS_TO_TICKS(500)) == pdTRUE);
    sentai_uart_restore_baudrate();
    sentai_uart_serial_close();
    sentai_uart_release(kUartOwnerMesh);
    if (locked) xSemaphoreGive(g_mesh_tx_mutex);

    printf("[mesh] stopped\r\n");
    return 0;
}

extern "C" int sentai_mesh_send_text(const char* text, uint32_t dest,
                                     uint8_t channel, int want_ack) {
    if (!g_mesh_running || !text) return -1;

    size_t text_len = strlen(text);
    if (text_len > MESH_MAX_TEXT_LEN) text_len = MESH_MAX_TEXT_LEN;

    meshtastic_Data data = meshtastic_Data_init_default;
    data.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
    data.payload.size = (pb_size_t)text_len;
    memcpy(data.payload.bytes, text, text_len);

    return mesh_send_toradio_packet(&data, dest, channel, want_ack != 0);
}

extern "C" int sentai_mesh_send_detection(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t class_id,
    int32_t gx_cm, int32_t gy_cm, int16_t width_cm,
    uint32_t dest, uint8_t channel, int want_ack)
{
    if (!g_mesh_running) return -1;

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_mesh_tx_state);
    vision_fill_new_detection(&vision, x, y, w, h, conf, class_id,
                              gx_cm, gy_cm, width_cm);

    return mesh_encode_and_send(&vision, dest, channel, want_ack);
}

extern "C" int sentai_mesh_send_update(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint8_t x, uint8_t y, uint8_t w, uint8_t h,
    uint32_t conf, uint32_t age,
    int32_t gx_cm, int32_t gy_cm,
    uint32_t dest, uint8_t channel, int want_ack)
{
    if (!g_mesh_running) return -1;

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_mesh_tx_state);
    vision_fill_update(&vision, x, y, w, h, conf, age, gx_cm, gy_cm);

    return mesh_encode_and_send(&vision, dest, channel, want_ack);
}

extern "C" int sentai_mesh_send_delete(
    uint32_t sensor_id, uint32_t track_id, uint32_t alarm_type,
    uint32_t timestamp_utc, uint32_t seq,
    uint32_t reason, uint32_t age, uint32_t total_hits,
    int32_t last_gx_cm, int32_t last_gy_cm,
    uint32_t dest, uint8_t channel, int want_ack)
{
    if (!g_mesh_running) return -1;

    visionmesh_VisionMessage vision = visionmesh_VisionMessage_init_zero;
    vision_fill_header(&vision, sensor_id, track_id, alarm_type, timestamp_utc, seq);
    vision_attach_metadata(&vision, &g_mesh_tx_state);
    vision_fill_delete(&vision, reason, age, total_hits, last_gx_cm, last_gy_cm);

    return mesh_encode_and_send(&vision, dest, channel, want_ack);
}

extern "C" int sentai_mesh_text_available(void) {
    if (!g_mesh_text_queue) return 0;
    return (int)uxQueueMessagesWaiting(g_mesh_text_queue);
}

extern "C" int sentai_mesh_receive_text(mesh_rx_msg_t* msg) {
    if (!g_mesh_text_queue || !msg) return 0;
    return (xQueueReceive(g_mesh_text_queue, msg, 0) == pdTRUE) ? 1 : 0;
}

extern "C" int sentai_mesh_receive_text_wait(mesh_rx_msg_t* msg, int timeout_ms) {
    if (!g_mesh_text_queue || !msg) return 0;
    // Guard against negative timeout_ms causing unintentional portMAX_DELAY (COM-H1(c)).
    if (timeout_ms <= 0) {
        return (xQueueReceive(g_mesh_text_queue, msg, 0) == pdTRUE) ? 1 : 0;
    }
    if (timeout_ms > 60000) timeout_ms = 60000;
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    return (xQueueReceive(g_mesh_text_queue, msg, ticks) == pdTRUE) ? 1 : 0;
}

extern "C" int sentai_mesh_request_config(uint32_t config_id) {
    if (!g_mesh_running) return -1;

    meshtastic_ToRadio toRadio = meshtastic_ToRadio_init_default;
    toRadio.which_payload_variant = meshtastic_ToRadio_want_config_id_tag;
    toRadio.want_config_id = config_id;

    uint8_t buf[32];
    pb_ostream_t stream = pb_ostream_from_buffer(buf, sizeof(buf));
    if (!pb_encode(&stream, meshtastic_ToRadio_fields, &toRadio)) {
        return -2;
    }
    return mesh_send_frame(buf, (int)stream.bytes_written);
}

extern "C" int sentai_mesh_is_running(void) {
    return g_mesh_running;
}

extern "C" uint32_t sentai_mesh_my_node_num(void) {
    return g_mesh_my_node_num;
}
