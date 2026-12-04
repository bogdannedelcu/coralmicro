// C++ HAL bridge for the 'sentai' MicroPython module
// Bridges MicroPython C code to coralmicro C++ APIs

#include "libs/base/console_m7.h"
#include "libs/base/filesystem.h"
#include "libs/base/fx_user_fs.h"
#include "libs/base/led.h"
#include "libs/base/gpio.h"
#include "libs/lis2dux12/lis2dux12.h"
#include "libs/t5838/t5838.h"
#include "libs/base/main_freertos_m7.h"

// Built-in help() text (referenced by MICROPY_PY_BUILTINS_HELP_TEXT)
extern "C" const char sentai_help_builtin_text[] =
    "Welcome to SentAI MicroPython on Coral Dev Board Micro!\n"
    "\n"
    "Quick reference:\n"
    "  sentai.help()          -- full SentAI API help (from flash)\n"
    "  sentai.help('tpu')     -- help for a specific module\n"
    "  sentai.help('all')     -- show all documentation\n"
    "  sentai.status()        -- system status\n"
    "  dir(sentai)            -- list all sentai attributes\n"
    "\n"
    "For detailed help on any object: help(obj)\n";
#include "libs/audio/audio_driver.h"
#include "libs/audio/audio_service.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/queue.h"
#include "third_party/nxp/rt1176-sdk/middleware/littlefs/lfs.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_lpuart.h"

#include <cstring>
#include <vector>

// Shine fixed-point MP3 encoder (C library)
extern "C" {
#include "layer3.h"
}

extern "C" {

static volatile int g_sentai_led_state = 0;

void sentai_led_set(int on) {
    g_sentai_led_state = on ? 1 : 0;
    coralmicro::LedSet(coralmicro::Led::kUser, on != 0);
}

int sentai_led_get(void) {
    return g_sentai_led_state;
}

void sentai_sleep_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

uint32_t sentai_ticks_ms(void) {
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

int sentai_console_read(char* buf, int size) {
    return coralmicro::ConsoleM7::GetSingleton()->Read(buf, size);
}

void sentai_console_write(const char* buf, int size) {
    coralmicro::ConsoleM7::GetSingleton()->Write(const_cast<char*>(buf), size);
}

// ===================== Filesystem bridge =====================
// Convention: paths starting with "$/" access the SYSTEM partition (read-only).
// All other paths use the USER partition.
// Example: sentai.fs.ls("$/") lists the system partition root.

// Helper: check if path targets system partition, return stripped path.
static inline bool is_sys_path(const char* path, const char** real) {
    if (path[0] == '$' && path[1] == '/') {
        *real = path + 1;  // keep the leading '/' for LFS
        return true;
    }
    *real = path;
    return false;
}

// Force-format the user LFS partition. Returns 1 on success, 0 on failure.
int sentai_fs_format(void) {
    return coralmicro::LfsUserInit(/*force_format=*/true) ? 1 : 0;
}

// Read file into caller-provided buffer. Returns bytes read, or -1 on error.
int sentai_fs_read(const char* path, uint8_t* buf, int max_size) {
    const char* real;
    if (is_sys_path(path, &real)) {
        return (int)coralmicro::LfsReadFile(real, buf, (size_t)max_size);
    }
    return (int)coralmicro::LfsUserReadFile(path, buf, (size_t)max_size);
}

// Get file size. Returns -1 if not found.
int sentai_fs_size(const char* path) {
    const char* real;
    if (is_sys_path(path, &real)) {
        lfs_file_t f;
        if (lfs_file_open(coralmicro::Lfs(), &f, real, LFS_O_RDONLY) < 0) return -1;
        int sz = (int)lfs_file_size(coralmicro::Lfs(), &f);
        lfs_file_close(coralmicro::Lfs(), &f);
        return sz;
    }
    return (int)coralmicro::LfsUserSize(path);
}

// Check if file exists.
int sentai_fs_file_exists(const char* path) {
    const char* real;
    if (is_sys_path(path, &real)) {
        return coralmicro::LfsFileExists(real) ? 1 : 0;
    }
    return coralmicro::LfsUserFileExists(path) ? 1 : 0;
}

// Check if directory exists.
int sentai_fs_dir_exists(const char* path) {
    const char* real;
    if (is_sys_path(path, &real)) {
        struct lfs_info info;
        return (lfs_stat(coralmicro::Lfs(), real, &info) >= 0 &&
                info.type == LFS_TYPE_DIR) ? 1 : 0;
    }
    return coralmicro::LfsUserDirExists(path) ? 1 : 0;
}

// Write buffer to file. Returns 1 on success, 0 on failure.
int sentai_fs_write(const char* path, const uint8_t* buf, int size) {
    return coralmicro::LfsUserWriteFile(path, buf, (size_t)size) ? 1 : 0;
}

// Append buffer to file (creating it if absent). Returns 1 on success.
int sentai_fs_append(const char* path, const uint8_t* buf, int size) {
    return coralmicro::LfsUserAppendFile(path, buf, (size_t)size) ? 1 : 0;
}

// Force FAT-table flush to NAND.  Phase 3.2 dropped per-write
// fx_media_flush for perf; callers that need crash/power-cycle
// durability for their LAST writes (e.g. uploading /main.py over
// REPL) MUST call this before sys.reset() or removing power.
// Returns 1 on success, 0 on failure (volume not mounted, mutex
// timeout).
extern "C" int FxUserSync(void);
int sentai_fs_sync(void) {
    return FxUserSync();
}

// Remove file or empty directory. Returns 0 on success.
int sentai_fs_remove(const char* path) {
    return coralmicro::LfsUserRemove(path);
}

// Create directories (mkdir -p). Returns 1 on success.
int sentai_fs_makedirs(const char* path) {
    return coralmicro::LfsUserMakeDirs(path) ? 1 : 0;
}

// List directory entries. Calls callback for each entry.
// callback(name, type, size, user_data) - type: 1=file, 2=dir
// Returns number of entries, or -1 on error.
// Paths starting with $/ use the system partition (still LittleFS).
struct ListDirCtx {
    void (*cb)(const char* name, int type, int size, void* ud);
    void* user_data;
};
static int listdir_cb_user(const FxDirEntry* e, void* user) {
    ListDirCtx* ctx = static_cast<ListDirCtx*>(user);
    int t = e->is_dir ? 2 : 1;
    ctx->cb(e->name, t, (int)e->size, ctx->user_data);
    return 0;
}

int sentai_fs_listdir(const char* path,
                     void (*callback)(const char* name, int type, int size, void* ud),
                     void* user_data) {
    const char* real;
    bool sys = is_sys_path(path, &real);
    if (!sys) {
        /* User partition: FileX. */
        ListDirCtx ctx = { callback, user_data };
        return FxUserListDir(real, listdir_cb_user, &ctx);
    }
    /* System partition: LittleFS (kept). */
    lfs_t* lfs = coralmicro::Lfs();
    lfs_dir_t dir;
    int err = lfs_dir_open(lfs, &dir, real);
    if (err < 0) return -1;
    struct lfs_info info;
    int count = 0;
    while (lfs_dir_read(lfs, &dir, &info) > 0) {
        if (info.name[0] == '.' &&
            (info.name[1] == '\0' ||
             (info.name[1] == '.' && info.name[2] == '\0')))
            continue;
        int t = (info.type == LFS_TYPE_DIR) ? 2 : 1;
        callback(info.name, t, (int)info.size, user_data);
        count++;
    }
    lfs_dir_close(lfs, &dir);
    return count;
}

// ===================== USB Serial bridge =====================
// Reuses the console's CDC ACM port (ttyACM0 on host).
// When open: printf goes to UART only, USB is reserved for Python.
// When closed: normal console (printf → UART + USB).

int sentai_usb_serial_open(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UsbSerialOpen() ? 1 : 0;
}

void sentai_usb_serial_close(void) {
    coralmicro::ConsoleM7::GetSingleton()->UsbSerialClose();
}

int sentai_usb_serial_is_open(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UsbSerialIsOpen() ? 1 : 0;
}

int sentai_usb_serial_write(const uint8_t* buf, int size) {
    return coralmicro::ConsoleM7::GetSingleton()->UsbTransmit(buf, (size_t)size) ? size : -1;
}

int sentai_usb_serial_read(uint8_t* buf, int max_size, int timeout_ms) {
    return coralmicro::ConsoleM7::GetSingleton()->UsbRead(buf, max_size, timeout_ms);
}

int sentai_usb_serial_available(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UsbAvailable();
}

// ===================== REPL target control =====================

int sentai_console_set_target(int target) {
    using RT = coralmicro::ConsoleM7::ReplTarget;
    auto t = (target == 0) ? RT::kUsb : RT::kUart;
    coralmicro::ConsoleM7::GetSingleton()->SetReplTarget(t);
    return 0;
}

int sentai_console_get_target(void) {
    using RT = coralmicro::ConsoleM7::ReplTarget;
    return (coralmicro::ConsoleM7::GetSingleton()->GetReplTarget() == RT::kUsb) ? 0 : 1;
}

// ===================== UART Serial bridge =====================
// Centralized LPUART6 ownership arbitration (COM-C1):
//   0 = NONE
//   1 = UART  (raw sentai.uart)
//   2 = LINK  (sentai.link MAVLink)
//   3 = MESH  (sentai.mesh Meshtastic)
//   4 = CRAZY (sentai.crazy Crazyflie)
static volatile int g_sentai_uart_owner = 0;

int sentai_uart_claim(int owner) {
    if (owner < 1 || owner > 4) return -2;
    int rc = -1;
    taskENTER_CRITICAL();
    if (g_sentai_uart_owner == 0 || g_sentai_uart_owner == owner) {
        g_sentai_uart_owner = owner;
        rc = 0;
    }
    taskEXIT_CRITICAL();
    return rc;
}

void sentai_uart_release(int owner) {
    taskENTER_CRITICAL();
    if (g_sentai_uart_owner == owner) {
        g_sentai_uart_owner = 0;
    }
    taskEXIT_CRITICAL();
}

int sentai_uart_owner(void) {
    int owner;
    taskENTER_CRITICAL();
    owner = g_sentai_uart_owner;
    taskEXIT_CRITICAL();
    return owner;
}

const char* sentai_uart_owner_name(int owner) {
    switch (owner) {
        case 0:  return "none";
        case 1:  return "uart";
        case 2:  return "link";
        case 3:  return "mesh";
        case 4:  return "crazy";
        default: return "unknown";
    }
}

int sentai_uart_serial_open(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UartSerialOpen() ? 1 : 0;
}

void sentai_uart_serial_close(void) {
    coralmicro::ConsoleM7::GetSingleton()->UartSerialClose();
}

int sentai_uart_serial_is_open(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UartSerialIsOpen() ? 1 : 0;
}

int sentai_uart_serial_write(const uint8_t* buf, int size) {
    return coralmicro::ConsoleM7::GetSingleton()->UartTransmit(buf, (size_t)size) ? size : -1;
}

int sentai_uart_serial_read(uint8_t* buf, int max_size, int timeout_ms) {
    // Guard against negative timeout_ms triggering portMAX_DELAY in ConsoleM7::UartRead.
    if (timeout_ms < 0) timeout_ms = 0;
    if (timeout_ms > 60000) timeout_ms = 60000;
    return coralmicro::ConsoleM7::GetSingleton()->UartRead(buf, max_size, timeout_ms);
}

int sentai_uart_serial_available(void) {
    return coralmicro::ConsoleM7::GetSingleton()->UartAvailable();
}

// ===================== UART baudrate =====================
// LPUART6 is the M7 debug console UART.
// Clock source: OSC_RC_48M_DIV2 = 24 MHz (configured in board init).

#define LPUART6_CLOCK_FREQ  24000000U

static volatile uint32_t g_sentai_uart_baudrate = 115200U;

uint32_t sentai_uart_get_baudrate(void) {
    return g_sentai_uart_baudrate;
}

void sentai_uart_set_baudrate(uint32_t baudrate) {
    if (baudrate > 0) g_sentai_uart_baudrate = baudrate;
    LPUART_SetBaudRate(LPUART6, baudrate, LPUART6_CLOCK_FREQ);
}

void sentai_uart_restore_baudrate(void) {
    g_sentai_uart_baudrate = 115200U;
    LPUART_SetBaudRate(LPUART6, 115200U, LPUART6_CLOCK_FREQ);
}

// ===================== Help file (embedded in .help_data SDRAM section) =====================
// Written directly to SDRAM by elfloader (VMA=LMA). SDRAM content preserved across
// sentai_runtime startup (SEMC re-init does not erase DRAM cells).
extern "C" const unsigned char help_txt_data[];
extern "C" const unsigned int help_txt_data_len;

int sentai_help_read(char* buf, int max_size) {
    int to_copy = ((int)help_txt_data_len < max_size - 1)
                  ? (int)help_txt_data_len : (max_size - 1);
    memcpy(buf, help_txt_data, to_copy);
    buf[to_copy] = '\0';
    return to_copy;
}

const char* sentai_help_data(int* out_len) {
    if (out_len) *out_len = (int)help_txt_data_len;
    return reinterpret_cast<const char*>(help_txt_data);
}

// ===================== IMU (LIS2DU12 accelerometer) =====================

static coralmicro::Lis2dux12 g_imu;  // LIS2DUX12, board rev 2026-10 (I2C5 @0x19)
static bool g_imu_initialized = false;

static uint8_t g_imu_addr = 0;

// LIS2DUX12 I2C address is 0x18 | SA0.  The schematic strap was read as
// SA0 = 1 (0x19), but on unit 58eb after a true power cycle (2026-10-31) the
// part answered at 0x18 once woken from deep power-down -- and the wake
// write to 0x3E is accepted (NAKed but executed, AN5909 3.1.1) at either
// address.  Try both; remember the one that passed WHO_AM_I.
int sentai_imu_init(void) {
    if (g_imu_initialized) return 0;  // already initialized
    // Right after a cold power-up the part needs more than one wake write +
    // 25 ms before WHO_AM_I answers (58eb, 2026-10-31: the boot probe failed,
    // the same call a few seconds later passed).  Up to 3 rounds over both
    // addresses, 30 ms apart; bounded (< 400 ms worst case).
    static const uint8_t kAddrs[2] = {0x19, 0x18};
    for (int round = 0; round < 3; ++round) {
        for (int i = 0; i < 2; ++i) {
            if (g_imu.Init(I2C5Handle(), kAddrs[i])) {
                g_imu_addr = kAddrs[i];
                g_imu_initialized = true;
                printf("[LIS2DUX12] ready at 0x%02X (round %d)\r\n", g_imu_addr, round);
                return 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    return -1;  // init failed at both addresses
}
int sentai_imu_address(void) { return g_imu_initialized ? (int)g_imu_addr : -1; }

// ---- IMU bus diagnostics (I2C5): probe / raw register access ----------
// Bounded single transfers through the RTOS LPI2C handle (same path the
// driver uses).  Used to tell "device absent / NAK" from "device answers but
// WHO_AM_I wrong" when imu.init() fails (board rev 2026-10 bring-up).
static int imu_i2c_xfer(uint8_t addr, lpi2c_direction_t dir, int reg, uint8_t* data, size_t len) {
    lpi2c_master_transfer_t t{};
    t.flags = kLPI2C_TransferDefaultFlag;
    t.slaveAddress = addr;
    t.direction = dir;
    t.subaddress = (reg >= 0) ? (uint32_t)reg : 0u;
    t.subaddressSize = (reg >= 0) ? 1 : 0;
    t.data = data;
    t.dataSize = len;
    status_t st = LPI2C_RTOS_Transfer(I2C5Handle(), &t);
    return (st == kStatus_Success) ? 0 : (int)st;
}
int sentai_imu_i2c_probe(int addr) {           // 0 = ACK, else LPI2C status (NAK = 1105)
    uint8_t dummy = 0;
    return imu_i2c_xfer((uint8_t)addr, kLPI2C_Read, -1, &dummy, 1);
}
int sentai_imu_reg_read(int reg) {              // value 0..255 or negative LPI2C status
    uint8_t v = 0;
    int rc = imu_i2c_xfer(0x19, kLPI2C_Read, reg, &v, 1);
    return rc == 0 ? (int)v : -rc;
}
int sentai_imu_reg_write(int reg, int val) {    // 0 or negative LPI2C status
    uint8_t v = (uint8_t)val;
    int rc = imu_i2c_xfer(0x19, kLPI2C_Write, reg, &v, 1);
    return rc == 0 ? 0 : -rc;
}

int sentai_imu_read_accel(float* x_mg, float* y_mg, float* z_mg, float* temp_c) {
    // F18 follow-up (build 1685): self-healing read.  If the part was
    // power-cycled (1V8_INT rail) it sits in deep power-down and NAKs; the
    // first failing I2C transfer drops the init flag and the next call
    // re-runs the bounded wake/init sequence (<= ~400 ms) before reading.
    if (!g_imu_initialized) {
        if (sentai_imu_init() != 0) return -1;
    }
    bool ready = false;
    if (!g_imu.IsDataReady(&ready)) {
        g_imu_initialized = false;
        printf("[LIS2DUX12] status read failed -> re-init on next call\r\n");
        return -3;
    }
    if (!ready) return -2;  // data not ready (normal between samples)
    
    coralmicro::AccelData data;
    if (!g_imu.ReadData(&data)) {
        g_imu_initialized = false;
        printf("[LIS2DUX12] read failed -> re-init on next call\r\n");
        return -3;  // read failed
    }
    
    *x_mg = data.x_mg;
    *y_mg = data.y_mg;
    *z_mg = data.z_mg;
    *temp_c = data.temp_deg_c;
    return 0;
}

// ===================== IMU Event Queue (Pattern B: REPL polls events) =====================
// Background FreeRTOS task configures LIS2DU12 hardware double-tap and polls
// TAP_SRC at 50 Hz. Detected events are pushed into a FreeRTOS queue.
// REPL drains the queue with sentai_imu_tap_poll() — see modsentai_imu.c bindings.
//
// SetInt2DoubleTap is idempotent on the chip side, so restarting the event
// task is safe if the caller explicitly stops/starts it.

#define SENTAI_IMU_EV_NONE        0u
#define SENTAI_IMU_EV_DOUBLE_TAP  1u
#define SENTAI_IMU_EVQ_DEPTH      16

static QueueHandle_t s_imu_evq      = nullptr;
static TaskHandle_t  s_imu_ev_task  = nullptr;
static volatile bool s_imu_ev_run   = false;

// Software double-tap clustering parameters (applied on top of HW SINGLE):
// two singles within DTAP_WINDOW_MS, separated by at least DTAP_REFRACTORY_MS,
// produce one DOUBLE_TAP event. Values per ST AN5453 §4 conventions for
// human gestures at 100 Hz ODR.
#define DTAP_WINDOW_MS         600u
#define DTAP_REFRACTORY_MS      80u
#define IMU_LED_PULSE_MS      1000u
#define IMU_POLL_PERIOD_MS      20u   // 50 Hz
#define IMU_I2C_ERR_DEGRADED    20u   // ~400 ms straight failure → degraded
#define IMU_I2C_ERR_FAIL       100u   // ~2 s straight failure → exit task

// Health/diagnostic counters. Read by future sentai.diag.imu_health() — for
// now consumed only by SERR_LOG so post-mortem can attribute degradation.
static volatile uint32_t s_imu_i2c_errors_total = 0;

// Bounded busy-wait counter for tap_stop join. We never sleep > IMU_STOP_*.
#define IMU_STOP_POLL_MS        10u
// 1 s total bounded wait: must outlast one full LPI2C transfer timeout
// (pin-low timeout 20 ms + RTOS handoff) with margin, so the cooperative
// exit wins in every case short of a truly wedged bus.  Force-deleting a
// task that may hold the LPI2C RTOS mutex deadlocks every other user of
// that bus (audit 2026-10-30, M8) -- it stays as the last resort only.
#define IMU_STOP_MAX_POLLS      100u

static void sentai_imu_event_task(void* p) {
    (void)p;
    TickType_t t_first_single = 0;
    bool       have_first     = false;
    TickType_t t_last_single  = 0;
    TickType_t t_led_off      = 0;          // 0 = LED is off
    uint32_t   i2c_err_streak = 0;          // consecutive I2C failures

    while (s_imu_ev_run) {
        const TickType_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

        // Non-blocking LED off: deadline-checked each loop iteration so we
        // do NOT lose tap events while a previous flash is "on".
        if (t_led_off != 0 && now_ms >= t_led_off) {
            coralmicro::LedSet(coralmicro::Led::kUser, false);
            t_led_off = 0;
        }

        if (!g_imu_initialized) {
            vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
            continue;
        }

        coralmicro::Lis2dux12::EventSources sources{};
        const int rc = g_imu.PollEvents(&sources) ? 0 : -1;
        if (rc != 0) {
            s_imu_i2c_errors_total++;
            if (++i2c_err_streak == IMU_I2C_ERR_DEGRADED) {
                // Soft degraded notification: log once per streak entry.
                printf("[imu_ev] DEGRADED: I2C errors=%u streak\r\n",
                       (unsigned)i2c_err_streak);
            }
            if (i2c_err_streak >= IMU_I2C_ERR_FAIL) {
                // Bus is stuck. Bail out so the next tap_start() can attempt
                // a clean re-init rather than spin here forever.
                printf("[imu_ev] I2C dead %u polls, exiting\r\n",
                       (unsigned)i2c_err_streak);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
            continue;
        }
        i2c_err_streak = 0;

        if (sources.single_tap
            && (now_ms - t_last_single) >= DTAP_REFRACTORY_MS) {
            t_last_single = now_ms;
            if (!have_first || (now_ms - t_first_single) > DTAP_WINDOW_MS) {
                // First single (or window expired) → arm for a potential
                // double.
                t_first_single = now_ms;
                have_first     = true;
            } else {
                // Second single within window → emit DOUBLE + non-blocking
                // LED pulse. Do NOT sleep here, the loop continues to drain
                // further taps and to age the LED-off deadline.
                have_first = false;
                uint32_t ev = SENTAI_IMU_EV_DOUBLE_TAP;
                if (uxQueueSpacesAvailable(s_imu_evq) == 0) {
                    uint32_t dump;
                    (void)xQueueReceive(s_imu_evq, &dump, 0);
                }
                (void)xQueueSend(s_imu_evq, &ev, 0);
                coralmicro::LedSet(coralmicro::Led::kUser, true);
                t_led_off = now_ms + IMU_LED_PULSE_MS;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
    }
    // Cooperative exit path. LED guaranteed off so we don't leave it lit.
    coralmicro::LedSet(coralmicro::Led::kUser, false);
    s_imu_ev_task = nullptr;
    vTaskDelete(nullptr);
}

int sentai_imu_tap_is_running(void) {
    return s_imu_ev_task != nullptr ? 1 : 0;
}

int sentai_imu_tap_start(void) {
    if (!g_imu_initialized) {
        if (sentai_imu_init() != 0) return -1;
    }
    if (s_imu_ev_task) return 0;  // already running
    // Replicate camera_streaming_http AccelTask init order exactly: first
    // SetInt2WakeUpThreshold (which ALSO inits the wake-up pipeline + sets
    // interrupts_enable=1 globally), THEN SetInt2DoubleTap on top. This is
    // the only working configuration we have empirical proof of.
    // We use a high wake-up threshold + axes-disabled so wake_up never
    // actually fires — only the pipeline init side-effect matters.
    if (!g_imu.SetInt2WakeUpThreshold(255, false, false, false)) return -5;
    if (!g_imu.SetInt2DoubleTap()) return -2;
    // HW SINGLE-tap detection works reliably via polling, but the chip's
    // DOUBLE-tap state machine is fragile when ALL_INT_SRC is polled
    // (clearing SINGLE_TAP_IA before the chip can latch the second tap).
    // Empirical: every individual tap is reported as single, never double.
    //
    // Final design: enable only SINGLE-tap on the chip (precise HW threshold
    // detection, no software magnitude calc), then cluster two singles into
    // a "double" event in the polling task. Best of both worlds: HW noise
    // immunity + software event policy. ST AN5453 §4 also lists this as
    // an acceptable consumer-side pattern when INT pin is not wired.
    //
    // Single-axis Z, threshold 2 LSB (~125 mg) — board lies flat so taps
    // arrive from above. Disable tap_double.en so SINGLE_TAP_IA fires
    // independently for each tap.
    // LIS2DUX12: one tap axis, peak threshold in 62.5 mg steps (2 ~ 125 mg),
    // SINGLE only; doubles are clustered in software below.
    if (!g_imu.ConfigureTap(LIS2DUX12_TAP_ON_Z, 2, /*single*/true, /*double*/false)) return -8;
    if (!s_imu_evq) {
        s_imu_evq = xQueueCreate(SENTAI_IMU_EVQ_DEPTH, sizeof(uint32_t));
        if (!s_imu_evq) return -3;
    }
    xQueueReset(s_imu_evq);
    s_imu_ev_run = true;
    BaseType_t rc = xTaskCreate(sentai_imu_event_task, "imu_ev", 768,
                                nullptr, 3, &s_imu_ev_task);
    if (rc != pdPASS) {
        s_imu_ev_run = false;
        return -4;
    }
    return 0;
}

int sentai_imu_tap_stop(void) {
    TaskHandle_t handle = s_imu_ev_task;
    if (handle) {
        s_imu_ev_run = false;
        // Bounded cooperative wait. After IMU_STOP_MAX_POLLS * IMU_STOP_POLL_MS
        // we force-delete the task — this prevents tap_stop() from silently
        // becoming a no-op if the event task is wedged in I2C.
        unsigned waited = 0;
        for (; waited < IMU_STOP_MAX_POLLS && s_imu_ev_task; ++waited) {
            vTaskDelay(pdMS_TO_TICKS(IMU_STOP_POLL_MS));
        }
        if (s_imu_ev_task) {
            printf("[imu_ev] cooperative stop timed out, force delete\r\n");
            vTaskDelete(handle);
            s_imu_ev_task = nullptr;
            coralmicro::LedSet(coralmicro::Led::kUser, false);
        }
    }
    // Best-effort: clear chip-side latched state so a subsequent RAM-flash
    // does not boot into a still-armed wake_up/tap pipeline that prevents
    // Init() from soft-resetting the chip cleanly.
    if (g_imu_initialized) {
        (void)g_imu.DisableEvents();  // int off, INT1/INT2 un-routed, flags read-cleared
    }
    return 0;
}

int sentai_imu_tap_poll(int timeout_ms, uint32_t* ev_out) {
    if (!s_imu_evq) return -1;
    TickType_t wait = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    uint32_t ev = SENTAI_IMU_EV_NONE;
    if (xQueueReceive(s_imu_evq, &ev, wait) == pdTRUE) {
        if (ev_out) *ev_out = ev;
        return 1;
    }
    return 0;
}

// ===================== Microphone (PDM → WAV) =====================

// Maximum recording: 10 seconds at 16 kHz = 160 000 samples × 2 bytes = 320 KB.
// Placed in SDRAM BSS to avoid overflowing the 224 KB DTCM m_data region.
static constexpr size_t kMicMaxSeconds = 10;
static constexpr int    kMicSampleRate = 16000;
static constexpr size_t kMicMaxSamples = kMicSampleRate * kMicMaxSeconds;

// DMA buffers for PDM audio — in SDRAM BSS (16 kHz is slow enough for SDRAM).
// 4 DMA buffers × 800 samples = 3200 int32 = 12.8 KB.
__attribute__((section(".sdram_bss")))
static coralmicro::AudioDriverBuffers<4, 3200> g_mic_audio_buffers;

// Static recording buffer in SDRAM BSS (320 KB).
__attribute__((section(".sdram_bss")))
static int16_t g_mic_rec_buf[kMicMaxSamples];
static volatile size_t g_mic_rec_pos = 0;      // write position (wraps in ring)
static volatile size_t g_mic_ring_size = 0;     // ring buffer size in samples
static volatile bool   g_mic_rec_wrapped = false; // true after first wrap
static volatile bool   g_mic_recording = false;

// RMS level — updated every DMA callback (~50 ms).  Stored as centi-dB (dB × 100)
// so the level is an integer for efficiency.  Silence ≈ 0, loud ≈ 9000.
static volatile int g_mic_level_cdb = 0;

// Static AudioDriver (the object itself is tiny; DMA buffers are separate).
static coralmicro::AudioDriver g_mic_driver(g_mic_audio_buffers);
// AudioService must be constructed/destructed to start/stop the mic task.
// We use placement-new into a static aligned buffer to avoid heap.
__attribute__((section(".sdram_bss"), aligned(8)))
static uint8_t g_mic_svc_storage[sizeof(coralmicro::AudioService)];
static coralmicro::AudioService* g_mic_svc_ptr = nullptr;

// File counter for auto-incrementing filenames.
static int g_mic_file_counter = 0;

// Monitor-only mode: mic is on for level() but not recording.
static bool g_mic_monitor = false;

// Forward declaration for callback (used by mic_ensure_service).
static bool MicAudioCallback(void* ctx, const int32_t* samples,
                              size_t num_samples);

// Internal: ensure AudioService is running (for level monitoring or recording).
// Returns 0 on success, negative on error.
static int mic_ensure_service(void) {
    if (g_mic_svc_ptr) return 0;  // already running

    const coralmicro::AudioDriverConfig config{
        coralmicro::AudioSampleRate::k16000_Hz,
        /*num_dma_buffers=*/4,
        /*dma_buffer_size_ms=*/50};

    if (!g_mic_audio_buffers.CanHandle(config)) return -3;

    g_mic_svc_ptr = new (g_mic_svc_storage) coralmicro::AudioService(
        &g_mic_driver, config, /*task_priority=*/3,
        /*drop_first_samples_ms=*/150);
    g_mic_svc_ptr->AddCallback(nullptr, MicAudioCallback);
    return 0;
}

// Internal: stop AudioService entirely.
static void mic_stop_service(void) {
    if (!g_mic_svc_ptr) return;
    g_mic_svc_ptr->~AudioService();
    g_mic_svc_ptr = nullptr;
    g_mic_monitor = false;
}

// ---- integer log10 approximation for dB calculation ----
// Returns log10(x) × 1000 for x > 0, using integer math only.
// Accuracy: ~±1% for x > 100.
static int ilog10x1000(uint64_t x) {
    if (x == 0) return 0;
    // Count leading zeros to find the bit position.
    int bits = 63 - __builtin_clzll(x);  // floor(log2(x))
    // log10(x) = log2(x) / log2(10) ≈ bits × 301 / 1000
    return bits * 301;
}

// AudioService callback — runs from the audio FreeRTOS task.
// Accumulates int16 samples and computes RMS level every chunk.
//
// Cortex-M7 DSP optimizations:
//   RMS loop: __PKHTB packs top-16 of two int32 samples into one register,
//             __SMLALD does dual 16×16 signed MAC into 64-bit accumulator.
//             → processes 2 samples per iteration in a single cycle each.
//   Record loop: ring buffer with scalar writes (wraps at ring size).
static bool MicAudioCallback(void* ctx, const int32_t* samples,
                              size_t num_samples) {
    (void)ctx;

    // ---- RMS level (Cortex-M7 SIMD: 2 samples/iter) ----
    uint64_t sum = 0;
    size_t i = 0;
    // Process pairs: PKHTB extracts top halves, SMLALD squares+accumulates.
    for (; i + 1 < num_samples; i += 2) {
        // PKHTB(a, b, 16): result = [top16(a) | top16(b)]
        // Extracts the >>16 from both samples into one packed halfword register.
        uint32_t packed = __PKHTB(samples[i], samples[i + 1], 16);
        // SMLALD: sum += lo16(packed)^2 + hi16(packed)^2  (single cycle)
        sum = __SMLALD(packed, packed, sum);
    }
    // Handle odd remainder.
    if (i < num_samples) {
        int32_t s = samples[i] >> 16;
        sum += (int64_t)s * s;
    }
    // RMS in 16-bit scale: sqrt(sum / N).
    // dB = 20 × log10(rms).  We avoid float: store as centi-dB (× 100).
    // 20 × log10(rms) = 20 × 0.5 × log10(sum/N) = 10 × log10(sum/N).
    // Using ilog10x1000: result in milli-log10, so × 10 / 1000 = / 100.
    // We want centibels: 10 × log10(sum/N) × 100 = ilog10x1000(sum/N).
    if (num_samples > 0 && sum > 0) {
        g_mic_level_cdb = ilog10x1000(sum / num_samples);
    } else {
        g_mic_level_cdb = 0;
    }

    // Record into ring buffer (wraps to keep last N seconds).
    if (g_mic_recording) {
        size_t pos = g_mic_rec_pos;
        const size_t ring = g_mic_ring_size;
        for (size_t j = 0; j < num_samples; ++j) {
            g_mic_rec_buf[pos] = static_cast<int16_t>(samples[j] >> 16);
            if (++pos >= ring) {
                pos = 0;
                g_mic_rec_wrapped = true;
            }
        }
        g_mic_rec_pos = pos;
    }

    return true;
}

// sentai_mic_start(seconds) — start continuous ring-buffer recording.
// Ring keeps the last `seconds` of audio (default 10, max 10).
// If mic was already in monitor mode (from level()), just enables recording.
// Returns 0 on success, negative on error.
int sentai_mic_start(int max_seconds) {
    if (max_seconds < 1) max_seconds = 10;
    if (max_seconds > (int)kMicMaxSeconds) max_seconds = (int)kMicMaxSeconds;

    // If already recording (not just monitoring), reject.
    if (g_mic_svc_ptr && !g_mic_monitor) return -2;

    // Prepare ring buffer.
    g_mic_ring_size = (size_t)(kMicSampleRate * max_seconds);
    g_mic_rec_pos = 0;
    g_mic_rec_wrapped = false;
    g_mic_recording = true;
    g_mic_monitor = false;  // now in recording mode

    // Ensure mic service is running (may already be from monitor mode).
    int rc = mic_ensure_service();
    if (rc < 0) return rc;

    printf("[mic] Ring recording started (%d s ring)\r\n", max_seconds);
    return 0;
}

// sentai_mic_stop() — stop mic, return number of samples captured.
int sentai_mic_stop(void) {
    if (!g_mic_svc_ptr) return -1;

    g_mic_recording = false;

    // Fully stop AudioService (powers off mic).
    mic_stop_service();

    int n = (int)g_mic_rec_pos;
    printf("[mic] Stopped. %d samples\r\n", n);
    return n;
}

// sentai_mic_busy() — 1 = recording, 0 = done/stopped, -1 = never started.
int sentai_mic_busy(void) {
    if (!g_mic_svc_ptr) return (g_mic_rec_pos > 0) ? 0 : -1;
    return g_mic_recording ? 1 : 0;
}

// sentai_mic_samples() — number of samples available in ring.
int sentai_mic_samples(void) {
    if (g_mic_rec_wrapped) return (int)g_mic_ring_size;
    return (int)g_mic_rec_pos;
}

// sentai_mic_is_initialized() — check if mic service is running.
int sentai_mic_is_initialized(void) {
    return g_mic_svc_ptr != nullptr ? 1 : 0;
}

// sentai_aifes_capture_mic() — copy latest N samples to output buffer.
// Used by AIfES from_mic() function.
// Returns: samples copied, or negative on error.
int sentai_aifes_capture_mic(int16_t* out, int samples) {
    if (!g_mic_svc_ptr) return -1;  // Mic not running
    if (!out || samples <= 0) return -3;
    if ((size_t)samples > g_mic_ring_size) return -5;  // Too many samples
    
    // Get the number of available samples
    size_t available = g_mic_rec_wrapped ? g_mic_ring_size : g_mic_rec_pos;
    if ((size_t)samples > available) {
        // Not enough samples yet, use what we have
        samples = (int)available;
        if (samples == 0) return -7;  // No samples available
    }
    
    // Calculate start position for latest N samples
    size_t pos = g_mic_rec_pos;
    size_t ring = g_mic_ring_size;
    size_t start = (pos + ring - samples) % ring;
    
    // Copy samples (already int16 in g_mic_rec_buf)
    for (int i = 0; i < samples; i++) {
        out[i] = g_mic_rec_buf[(start + i) % ring];
    }
    
    return samples;
}

// sentai_mic_level() — current RMS level in centi-dB (0 = silence, ~9000 = loud).
// Auto-starts mic in monitor mode if not already running.
int sentai_mic_level(void) {
    if (!g_mic_svc_ptr) {
        g_mic_recording = false;
        g_mic_monitor = true;
        if (mic_ensure_service() < 0) return -1;
    }
    return g_mic_level_cdb;
}

// sentai_mic_save_l3() — save ring buffer as /audio/recNNN.mp3 (shine fixed-point MP3).
// Pauses recording while encoding, then resumes with a fresh ring.
// Can be called while mic is running — no need to stop() first.
// Returns file size on success, negative on error.
int sentai_mic_save_l3(char* out_name, int name_size) {
    // Pause recording for a consistent snapshot of the ring.
    bool was_recording = g_mic_recording;
    g_mic_recording = false;

    size_t pos   = g_mic_rec_pos;
    bool wrapped = g_mic_rec_wrapped;
    size_t ring  = g_mic_ring_size;

    // Determine sample count and start offset in ring.
    size_t n, start;
    if (wrapped) {
        n = ring;       // full ring
        start = pos;    // oldest sample is at write head
    } else {
        n = pos;        // haven't wrapped yet
        start = 0;
    }

    if (n == 0) {
        g_mic_recording = was_recording;
        return -3;  // nothing to save
    }

    // Ensure /audio/ directory exists.
    coralmicro::LfsUserMakeDirs("/audio");

    char path[48];
    snprintf(path, sizeof(path), "/audio/rec%03d.mp3", g_mic_file_counter);
    g_mic_file_counter++;

    // Configure shine encoder: 16 kHz mono, 64 kbps.
    shine_config_t cfg;
    shine_set_config_mpeg_defaults(&cfg.mpeg);
    cfg.wave.channels   = PCM_MONO;
    cfg.wave.samplerate = kMicSampleRate;
    cfg.mpeg.bitr       = 64;
    cfg.mpeg.mode       = MONO;

    shine_t enc = shine_initialise(&cfg);
    if (!enc) {
        g_mic_recording = was_recording;
        return -4;
    }

    int spp = shine_samples_per_pass(enc);

    // Estimate max MP3 size: bitrate * duration + padding.
    size_t max_mp3 = (size_t)(cfg.mpeg.bitr * 1000 / 8) * (n / kMicSampleRate + 2) + 4096;
    uint8_t* mp3 = reinterpret_cast<uint8_t*>(pvPortMalloc(max_mp3));
    if (!mp3) { shine_close(enc); g_mic_recording = was_recording; return -4; }
    size_t mp3_pos = 0;

    // Temporary frame buffer for ring → linear copy (576 samples for MPEG2 L3).
    int16_t frame_buf[1152];  // max possible spp

    // Encode frame by frame, reading from ring buffer.
    for (size_t i = 0; i < n; i += (size_t)spp) {
        size_t frame_len = ((n - i) >= (size_t)spp) ? (size_t)spp : (n - i);
        // Copy from ring into linear frame_buf.
        for (size_t k = 0; k < frame_len; ++k) {
            frame_buf[k] = g_mic_rec_buf[(start + i + k) % ring];
        }
        // Zero-pad if last frame is short.
        for (size_t k = frame_len; k < (size_t)spp; ++k) {
            frame_buf[k] = 0;
        }
        int written = 0;
        unsigned char* data = shine_encode_buffer_interleaved(enc, frame_buf, &written);
        if (data && written > 0 && mp3_pos + (size_t)written <= max_mp3) {
            memcpy(mp3 + mp3_pos, data, (size_t)written);
            mp3_pos += (size_t)written;
        }
    }

    // Flush remaining encoder data.
    int written = 0;
    unsigned char* data = shine_flush(enc, &written);
    if (data && written > 0 && mp3_pos + (size_t)written <= max_mp3) {
        memcpy(mp3 + mp3_pos, data, (size_t)written);
        mp3_pos += (size_t)written;
    }

    shine_close(enc);

    bool ok = coralmicro::LfsUserWriteFile(path, mp3, mp3_pos);
    vPortFree(mp3);

    if (!ok) {
        g_mic_recording = was_recording;
        return -5;
    }

    // Reset ring and resume recording if it was active.
    g_mic_rec_pos = 0;
    g_mic_rec_wrapped = false;
    g_mic_recording = was_recording;

    // Copy filename to output.
    int len = (int)strlen(path);
    if (len >= name_size) len = name_size - 1;
    memcpy(out_name, path, len);
    out_name[len] = '\0';

    printf("[mic] Saved %s (%u bytes MP3, %u samples)\r\n",
           path, (unsigned)mp3_pos, (unsigned)n);
    return (int)mp3_pos;
}

}  // extern "C"

// ---- EXP-s279: wake sources for sentai.sys.power_off (sentai_power.cc) -------------------------
// Motion: LIS2DUX12 wake-up engine, latched, routed to INT1 (-> Q5 -> WAKEUP pin).  +/-2 g range:
// below 500 mg the fine weight is used (1 LSB = 7.8 mg), above it the coarse one (31.25 mg).
extern "C" int sentai_power_arm_motion(int mg) {
    if (sentai_imu_init() != 0) return -1;
    int thr = (mg < 500) ? (mg / 8) : ((mg * 64 / 2000) * 4);
    if (mg < 500) { if (thr < 1) thr = 1; if (thr > 63) thr = 63; }
    else          { if (thr < 64) thr = 64; if (thr > 252) thr = 252; }
    g_imu.DisableEvents();
    if (!g_imu.SetInt2WakeUpThreshold((uint8_t)thr, true, true, true)) return -2;
    vTaskDelay(pdMS_TO_TICKS(100));
    g_imu.ClearWakeUpInterrupt();           // drop whatever latched while it was being set up
    return 0;
}
// 1 = the IMU has a latched wake-up event, 0 = none, -1 = no answer.  Raw read (no init / reset).
extern "C" int sentai_power_motion_latched(void) {
    static const uint8_t kAddrs[] = {0x19, 0x18};
    for (uint8_t a : kAddrs) {
        uint8_t v = 0;
        if (imu_i2c_xfer(a, kLPI2C_Read, 0x24 /* ALL_INT_SRC */, &v, 1) == 0) return (v & 0x02) ? 1 : 0;
    }
    return -1;
}
// Sound: T5838 Always-Active-Detection mode A (analog, lowest power); WAKE -> Q1 -> WAKEUP pin.
extern "C" int sentai_power_arm_sound(int db) {
    static coralmicro::T5838Aad aad;
    sentai_mic_stop();                       // PDM must be stopped before the AAD mode set
    if (!aad.Init()) return -1;
    if (db < 60) db = 60;
    if (db > 95) db = 95;
    const coralmicro::T5838AadAConf conf = {coralmicro::kT5838AadALpf4_4kHz,
        static_cast<coralmicro::T5838AadAThr>(((db - 60) / 5) * 2)};
    return aad.AadAModeSet(conf) ? 0 : -2;
}
