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
#include "third_party/freertos_kernel/include/semphr.h"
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

// ===================== IMU (LIS2DUX12 accelerometer) =====================

static coralmicro::Lis2dux12 g_imu;  // LIS2DUX12, board rev 2026-10 (I2C5 @0x19/0x18)
static bool g_imu_initialized = false;
static uint8_t g_imu_addr = 0;
static volatile bool s_imu_faulted = false;

// Static mutex guarding g_imu / g_imu_initialized / g_imu_addr (HAL-H1).
static StaticSemaphore_t s_imu_mutex_buf;
static SemaphoreHandle_t s_imu_mutex = nullptr;

static bool imu_lock(uint32_t timeout_ms = 200u) {
    if (!s_imu_mutex) {
        taskENTER_CRITICAL();
        if (!s_imu_mutex) {
            s_imu_mutex = xSemaphoreCreateMutexStatic(&s_imu_mutex_buf);
        }
        taskEXIT_CRITICAL();
    }
    if (!s_imu_mutex) return false;
    return xSemaphoreTake(s_imu_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static void imu_unlock(void) {
    if (s_imu_mutex) xSemaphoreGive(s_imu_mutex);
}

// LIS2DUX12 I2C address is 0x18 | SA0.  The schematic strap was read as
// SA0 = 1 (0x19), but on unit 58eb after a true power cycle (2026-10-31) the
// part answered at 0x18 once woken from deep power-down -- and the wake
// write to 0x3E is accepted (NAKed but executed, AN5909 3.1.1) at either
// address.  Try both; remember the one that passed WHO_AM_I.
// Caller must hold s_imu_mutex.
static int imu_init_locked(void) {
    if (s_imu_faulted) return -9;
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

int sentai_imu_init(void) {
    if (s_imu_faulted) return -9;
    if (!imu_lock(500u)) return -11;
    const int rc = imu_init_locked();
    imu_unlock();
    return rc;
}

int sentai_imu_address(void) {
    if (s_imu_faulted) return -1;
    if (!imu_lock(100u)) return -1;
    const int addr = g_imu_initialized ? (int)g_imu_addr : -1;
    imu_unlock();
    return addr;
}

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
    if (s_imu_faulted) return -9;
    if (!imu_lock(200u)) return -11;
    uint8_t dummy = 0;
    const int rc = imu_i2c_xfer((uint8_t)addr, kLPI2C_Read, -1, &dummy, 1);
    imu_unlock();
    return rc;
}

int sentai_imu_reg_read(int reg) {              // value 0..255 or negative LPI2C status
    if (s_imu_faulted) return -9;
    if (!imu_lock(200u)) return -11;
    const uint8_t addr = (g_imu_initialized && g_imu_addr != 0) ? g_imu_addr : 0x19u;
    uint8_t v = 0;
    const int rc = imu_i2c_xfer(addr, kLPI2C_Read, reg, &v, 1);
    imu_unlock();
    return rc == 0 ? (int)v : -rc;
}

int sentai_imu_reg_write(int reg, int val) {    // 0 or negative LPI2C status
    if (s_imu_faulted) return -9;
    if (!imu_lock(200u)) return -11;
    const uint8_t addr = (g_imu_initialized && g_imu_addr != 0) ? g_imu_addr : 0x19u;
    uint8_t v = (uint8_t)val;
    const int rc = imu_i2c_xfer(addr, kLPI2C_Write, reg, &v, 1);
    imu_unlock();
    return rc == 0 ? 0 : -rc;
}

int sentai_imu_read_accel(float* x_mg, float* y_mg, float* z_mg, float* temp_c) {
    if (s_imu_faulted) return -9;
    if (!x_mg || !y_mg || !z_mg || !temp_c) return -4;
    if (!imu_lock(200u)) return -11;
    // F18 follow-up (build 1685): self-healing read.  If the part was
    // power-cycled (1V8_INT rail) it sits in deep power-down and NAKs; the
    // first failing I2C transfer drops the init flag and the next call
    // re-runs the bounded wake/init sequence (<= ~400 ms) before reading.
    if (!g_imu_initialized) {
        if (imu_init_locked() != 0) {
            imu_unlock();
            return -1;
        }
    }
    bool ready = false;
    if (!g_imu.IsDataReady(&ready)) {
        g_imu_initialized = false;
        imu_unlock();
        printf("[LIS2DUX12] status read failed -> re-init on next call\r\n");
        return -3;
    }
    if (!ready) {
        imu_unlock();
        return -2;  // data not ready (normal between samples)
    }

    coralmicro::AccelData data;
    if (!g_imu.ReadData(&data)) {
        g_imu_initialized = false;
        imu_unlock();
        printf("[LIS2DUX12] read failed -> re-init on next call\r\n");
        return -3;  // read failed
    }
    imu_unlock();

    *x_mg = data.x_mg;
    *y_mg = data.y_mg;
    *z_mg = data.z_mg;
    *temp_c = data.temp_deg_c;
    return 0;
}

// ===================== IMU Event Queue (Pattern B: REPL polls events) =====================
// Background FreeRTOS task configures LIS2DUX12 hardware single-tap and polls
// ALL_INT_SRC at 50 Hz. Detected events are pushed into a FreeRTOS queue.
// REPL drains the queue with sentai_imu_tap_poll() — see modsentai_imu.c bindings.

#define SENTAI_IMU_EV_NONE        0u
#define SENTAI_IMU_EV_DOUBLE_TAP  1u
#define SENTAI_IMU_EVQ_DEPTH      16

static QueueHandle_t s_imu_evq          = nullptr;
static TaskHandle_t  s_imu_ev_task      = nullptr;
static volatile bool s_imu_ev_run       = false;
static volatile bool s_imu_ev_active    = false;
static StaticSemaphore_t s_imu_ev_exit_sem_buf;
static SemaphoreHandle_t s_imu_ev_exit_sem = nullptr;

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

// Bounded join wait for tap_stop (ms): must outlast one full LPI2C transfer
// timeout with margin.  NEVER externally vTaskDelete() the event task because
// it may hold I2C5Handle()->mutex or s_imu_mutex (HAL-C1).
#define IMU_STOP_JOIN_MS      1000u

static void imu_ensure_exit_sem(void) {
    if (!s_imu_ev_exit_sem) {
        taskENTER_CRITICAL();
        if (!s_imu_ev_exit_sem) {
            s_imu_ev_exit_sem = xSemaphoreCreateBinaryStatic(&s_imu_ev_exit_sem_buf);
        }
        taskEXIT_CRITICAL();
    }
}

static void sentai_imu_event_task(void* p) {
    (void)p;
    TickType_t t_first_single = 0;
    bool       have_first     = false;
    TickType_t t_last_single  = 0;
    TickType_t t_led_off      = 0;          // 0 = LED is off
    uint32_t   i2c_err_streak = 0;          // consecutive I2C failures

    while (__atomic_load_n(&s_imu_ev_run, __ATOMIC_ACQUIRE)) {
        const TickType_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

        // Non-blocking LED off: deadline-checked each loop iteration so we
        // do NOT lose tap events while a previous flash is "on".
        if (t_led_off != 0 && now_ms >= t_led_off) {
            coralmicro::LedSet(coralmicro::Led::kUser, false);
            t_led_off = 0;
        }

        if (!imu_lock(50u)) {
            vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
            continue;
        }
        if (!__atomic_load_n(&s_imu_ev_run, __ATOMIC_ACQUIRE)) {
            imu_unlock();
            break;
        }
        if (!g_imu_initialized) {
            imu_unlock();
            vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
            continue;
        }

        coralmicro::Lis2dux12::EventSources sources{};
        const int rc = g_imu.PollEvents(&sources) ? 0 : -1;
        imu_unlock();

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
    __atomic_store_n(&s_imu_ev_active, false, __ATOMIC_RELEASE);
    if (s_imu_ev_exit_sem) {
        xSemaphoreGive(s_imu_ev_exit_sem);
    }
    vTaskDelete(nullptr);
}

int sentai_imu_tap_is_running(void) {
    return __atomic_load_n(&s_imu_ev_active, __ATOMIC_ACQUIRE) ? 1 : 0;
}

int sentai_imu_tap_start(void) {
    if (s_imu_faulted) return -9;
    imu_ensure_exit_sem();
    if (!imu_lock(500u)) return -11;
    if (s_imu_faulted) {
        imu_unlock();
        return -9;
    }
    if (!g_imu_initialized) {
        if (imu_init_locked() != 0) {
            imu_unlock();
            return -1;
        }
    }
    if (__atomic_load_n(&s_imu_ev_active, __ATOMIC_ACQUIRE)) {
        imu_unlock();
        return 0;  // already running
    }
    // Replicate camera_streaming_http AccelTask init order exactly: first
    // SetInt2WakeUpThreshold (which ALSO inits the wake-up pipeline + sets
    // interrupts_enable=1 globally), THEN SetInt2DoubleTap on top.
    if (!g_imu.SetInt2WakeUpThreshold(255, false, false, false)) {
        imu_unlock();
        return -5;
    }
    if (!g_imu.SetInt2DoubleTap()) {
        imu_unlock();
        return -2;
    }
    // LIS2DUX12: one tap axis, peak threshold in 62.5 mg steps (2 ~ 125 mg),
    // SINGLE only; doubles are clustered in software above.
    if (!g_imu.ConfigureTap(LIS2DUX12_TAP_ON_Z, 2, /*single*/true, /*double*/false)) {
        imu_unlock();
        return -8;
    }
    if (!s_imu_evq) {
        s_imu_evq = xQueueCreate(SENTAI_IMU_EVQ_DEPTH, sizeof(uint32_t));
        if (!s_imu_evq) {
            imu_unlock();
            return -3;
        }
    }
    xQueueReset(s_imu_evq);
    // Drain any stale exit token left by a prior self-exit on I2C failure.
    if (s_imu_ev_exit_sem) {
        (void)xSemaphoreTake(s_imu_ev_exit_sem, 0);
    }
    __atomic_store_n(&s_imu_ev_run, true, __ATOMIC_RELEASE);
    __atomic_store_n(&s_imu_ev_active, true, __ATOMIC_RELEASE);
    BaseType_t rc = xTaskCreate(sentai_imu_event_task, "imu_ev", 768,
                                nullptr, 3, &s_imu_ev_task);
    if (rc != pdPASS) {
        __atomic_store_n(&s_imu_ev_run, false, __ATOMIC_RELEASE);
        __atomic_store_n(&s_imu_ev_active, false, __ATOMIC_RELEASE);
        s_imu_ev_task = nullptr;
        imu_unlock();
        return -4;
    }
    imu_unlock();
    return 0;
}

int sentai_imu_tap_stop(void) {
    if (s_imu_faulted) return -9;
    imu_ensure_exit_sem();
    // Signal stop BEFORE checking active; do NOT hold s_imu_mutex while
    // waiting for cooperative exit (event task needs s_imu_mutex to finish
    // its current poll iteration).
    __atomic_store_n(&s_imu_ev_run, false, __ATOMIC_RELEASE);
    if (__atomic_load_n(&s_imu_ev_active, __ATOMIC_ACQUIRE)) {
        if (s_imu_ev_exit_sem) {
            (void)xSemaphoreTake(s_imu_ev_exit_sem, pdMS_TO_TICKS(IMU_STOP_JOIN_MS));
        }
        if (__atomic_load_n(&s_imu_ev_active, __ATOMIC_ACQUIRE)) {
            // HAL-C1: NEVER externally vTaskDelete() a task that may hold
            // I2C5Handle()->mutex or s_imu_mutex.  Fault-mark the IMU and
            // refuse further operations / DisableEvents() / respawn.
            s_imu_faulted = true;
            coralmicro::LedSet(coralmicro::Led::kUser, false);
            printf("[imu_ev] cooperative stop timed out; marking IMU faulted\r\n");
            return -10;
        }
    }
    // Best-effort: clear chip-side latched state so a subsequent RAM-flash
    // does not boot into a still-armed wake_up/tap pipeline.
    if (!imu_lock(200u)) return -11;
    if (g_imu_initialized) {
        (void)g_imu.DisableEvents();  // int off, INT1/INT2 un-routed, flags read-cleared
    }
    imu_unlock();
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
// Off-stack MP3 frame scratch for sentai_mic_save_l3() (2.3 KB, HAL-H1).
__attribute__((section(".sdram_bss")))
static int16_t s_mic_l3_frame_buf[1152];
static volatile size_t g_mic_rec_pos = 0;      // write position (wraps in ring)
static volatile size_t g_mic_ring_size = 0;     // ring buffer size in samples
static volatile bool   g_mic_rec_wrapped = false; // true after first wrap
static volatile bool   g_mic_recording = false;

// Static mutex guarding mic ring buffer state (HAL-H1).
static StaticSemaphore_t s_mic_ring_mutex_buf;
static SemaphoreHandle_t s_mic_ring_mutex = nullptr;

static bool mic_ring_lock(uint32_t timeout_ms = 100u) {
    if (!s_mic_ring_mutex) {
        taskENTER_CRITICAL();
        if (!s_mic_ring_mutex) {
            s_mic_ring_mutex = xSemaphoreCreateMutexStatic(&s_mic_ring_mutex_buf);
        }
        taskEXIT_CRITICAL();
    }
    if (!s_mic_ring_mutex) return false;
    return xSemaphoreTake(s_mic_ring_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static void mic_ring_unlock(void) {
    if (s_mic_ring_mutex) xSemaphoreGive(s_mic_ring_mutex);
}

// Shared T5838 AAD instance so power_off() can restore PDMCLK on abort/dry-run.
static coralmicro::T5838Aad g_t5838_aad;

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

    // Ensure PDMCLK pad is muxed to MIC_CLK in case T5838 AAD bitbang ran earlier.
    g_t5838_aad.RestorePdmClk();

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
    if (mic_ring_lock(10u)) {
        if (g_mic_recording && g_mic_ring_size > 0) {
            size_t pos = g_mic_rec_pos;
            const size_t ring = g_mic_ring_size;
            bool wrapped = g_mic_rec_wrapped;
            for (size_t j = 0; j < num_samples; ++j) {
                g_mic_rec_buf[pos] = static_cast<int16_t>(samples[j] >> 16);
                if (++pos >= ring) {
                    pos = 0;
                    wrapped = true;
                }
            }
            g_mic_rec_pos = pos;
            g_mic_rec_wrapped = wrapped;
        }
        mic_ring_unlock();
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

    // Prepare ring buffer atomically with respect to MicAudioCallback.
    if (!mic_ring_lock(200u)) return -4;
    g_mic_ring_size = (size_t)(kMicSampleRate * max_seconds);
    g_mic_rec_pos = 0;
    g_mic_rec_wrapped = false;
    g_mic_recording = true;
    g_mic_monitor = false;  // now in recording mode
    mic_ring_unlock();

    // Ensure mic service is running (may already be from monitor mode).
    int rc = mic_ensure_service();
    if (rc < 0) {
        if (mic_ring_lock(200u)) {
            g_mic_recording = false;
            mic_ring_unlock();
        }
        return rc;
    }

    printf("[mic] Ring recording started (%d s ring)\r\n", max_seconds);
    return 0;
}

// sentai_mic_stop() — stop mic, return number of samples captured.
int sentai_mic_stop(void) {
    if (!g_mic_svc_ptr) return -1;

    if (mic_ring_lock(200u)) {
        g_mic_recording = false;
        mic_ring_unlock();
    } else {
        g_mic_recording = false;
    }

    // Fully stop AudioService (powers off mic).
    mic_stop_service();

    size_t n = 0;
    if (mic_ring_lock(200u)) {
        n = g_mic_rec_wrapped ? g_mic_ring_size : g_mic_rec_pos;
        mic_ring_unlock();
    } else {
        n = g_mic_rec_wrapped ? g_mic_ring_size : g_mic_rec_pos;
    }
    printf("[mic] Stopped. %u samples\r\n", (unsigned)n);
    return (int)n;
}

// sentai_mic_busy() — 1 = recording, 0 = done/stopped, -1 = never started.
int sentai_mic_busy(void) {
    int res = -1;
    if (mic_ring_lock(50u)) {
        if (!g_mic_svc_ptr) {
            res = (g_mic_rec_wrapped || g_mic_rec_pos > 0) ? 0 : -1;
        } else {
            res = g_mic_recording ? 1 : 0;
        }
        mic_ring_unlock();
    }
    return res;
}

// sentai_mic_samples() — number of samples available in ring.
int sentai_mic_samples(void) {
    size_t n = 0;
    if (mic_ring_lock(50u)) {
        n = g_mic_rec_wrapped ? g_mic_ring_size : g_mic_rec_pos;
        mic_ring_unlock();
    }
    return (int)n;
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
    if (!mic_ring_lock(100u)) return -6;

    const size_t ring = g_mic_ring_size;
    if (ring == 0 || (size_t)samples > ring) {
        mic_ring_unlock();
        return -5;  // Too many samples
    }

    // Get the number of available samples
    const size_t pos = g_mic_rec_pos;
    const size_t available = g_mic_rec_wrapped ? ring : pos;
    if ((size_t)samples > available) {
        // Not enough samples yet, use what we have
        samples = (int)available;
        if (samples == 0) {
            mic_ring_unlock();
            return -7;  // No samples available
        }
    }

    // Calculate start position for latest N samples
    const size_t start = (pos + ring - (size_t)samples) % ring;

    // Copy samples (already int16 in g_mic_rec_buf)
    for (int i = 0; i < samples; i++) {
        out[i] = g_mic_rec_buf[(start + (size_t)i) % ring];
    }

    mic_ring_unlock();
    return samples;
}

// sentai_mic_level() — current RMS level in centi-dB (0 = silence, ~9000 = loud).
// Auto-starts mic in monitor mode if not already running.
int sentai_mic_level(void) {
    if (!g_mic_svc_ptr) {
        if (mic_ring_lock(100u)) {
            g_mic_recording = false;
            g_mic_monitor = true;
            mic_ring_unlock();
        } else {
            g_mic_recording = false;
            g_mic_monitor = true;
        }
        if (mic_ensure_service() < 0) return -1;
    }
    return g_mic_level_cdb;
}

// sentai_mic_save_l3() — save ring buffer as /audio/recNNN.mp3 (shine fixed-point MP3).
// Pauses recording while encoding, then resumes with a fresh ring.
// Can be called while mic is running — no need to stop() first.
// Returns file size on success, negative on error.
int sentai_mic_save_l3(char* out_name, int name_size) {
    if (!out_name || name_size <= 0) return -2;

    // Pause recording atomically for a consistent snapshot of the ring.
    if (!mic_ring_lock(200u)) return -6;
    const bool was_recording = g_mic_recording;
    g_mic_recording = false;
    const size_t pos   = g_mic_rec_pos;
    const bool wrapped = g_mic_rec_wrapped;
    const size_t ring  = g_mic_ring_size;
    mic_ring_unlock();

    auto restore_recording = [was_recording](bool reset_ring) {
        if (mic_ring_lock(200u)) {
            if (reset_ring) {
                g_mic_rec_pos = 0;
                g_mic_rec_wrapped = false;
            }
            g_mic_recording = was_recording;
            mic_ring_unlock();
        } else {
            g_mic_recording = was_recording;
        }
    };

    // Determine sample count and start offset in ring.
    size_t n = 0, start = 0;
    if (ring > 0) {
        if (wrapped) {
            n = ring;       // full ring
            start = pos;    // oldest sample is at write head
        } else {
            n = pos;        // haven't wrapped yet
            start = 0;
        }
    }

    if (n == 0 || ring == 0) {
        restore_recording(false);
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
        restore_recording(false);
        return -4;
    }

    const int spp = shine_samples_per_pass(enc);
    if (spp <= 0 || spp > (int)(sizeof(s_mic_l3_frame_buf) / sizeof(s_mic_l3_frame_buf[0]))) {
        shine_close(enc);
        restore_recording(false);
        return -4;
    }

    // Estimate max MP3 size: bitrate * duration + padding.
    size_t max_mp3 = (size_t)(cfg.mpeg.bitr * 1000 / 8) * (n / kMicSampleRate + 2) + 4096;
    uint8_t* mp3 = reinterpret_cast<uint8_t*>(pvPortMalloc(max_mp3));
    if (!mp3) {
        shine_close(enc);
        restore_recording(false);
        return -4;
    }
    size_t mp3_pos = 0;

    // Encode frame by frame using static .sdram_bss frame scratch (no 2.3 KB stack buf).
    for (size_t i = 0; i < n; i += (size_t)spp) {
        size_t frame_len = ((n - i) >= (size_t)spp) ? (size_t)spp : (n - i);
        // Copy from ring into linear s_mic_l3_frame_buf.
        for (size_t k = 0; k < frame_len; ++k) {
            s_mic_l3_frame_buf[k] = g_mic_rec_buf[(start + i + k) % ring];
        }
        // Zero-pad if last frame is short.
        for (size_t k = frame_len; k < (size_t)spp; ++k) {
            s_mic_l3_frame_buf[k] = 0;
        }
        int written = 0;
        unsigned char* data = shine_encode_buffer_interleaved(enc, s_mic_l3_frame_buf, &written);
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
        restore_recording(false);
        return -5;
    }

    // Reset ring and resume recording if it was active.
    restore_recording(true);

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
    // Stop background tap polling task cleanly BEFORE reconfiguring LIS2DUX12 wake-up (HAL-H1).
    if (sentai_imu_tap_stop() != 0) return -3;
    if (!imu_lock(500u)) return -4;
    if (imu_init_locked() != 0) {
        imu_unlock();
        return -1;
    }
    int thr = (mg < 500) ? (mg / 8) : ((mg * 64 / 2000) * 4);
    if (mg < 500) { if (thr < 1) thr = 1; if (thr > 63) thr = 63; }
    else          { if (thr < 64) thr = 64; if (thr > 252) thr = 252; }
    g_imu.DisableEvents();
    if (!g_imu.SetInt2WakeUpThreshold((uint8_t)thr, true, true, true)) {
        imu_unlock();
        return -2;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    g_imu.ClearWakeUpInterrupt();           // drop whatever latched while it was being set up
    imu_unlock();
    return 0;
}
// Hardware single/double/triple tap wake on LIS2DUX12 Z axis routed to INT1 and INT2
// (INT2 drives Q5 -> WAKEUP on rev 1.1; both pins routed for rev 1.0/1.1 compatibility).
extern "C" int sentai_power_arm_tap(int count) {
    if (count < 1 || count > 3) return -5;
    if (sentai_imu_tap_stop() != 0) return -3;
    if (!imu_lock(500u)) return -4;
    if (imu_init_locked() != 0) {
        imu_unlock();
        return -1;
    }
    g_imu.DisableEvents();
    // peak_ths=6 (~375 mg) rejects gentle desk sliding/handling while firing
    // reliably on intentional crisp double/triple taps.
    if (!g_imu.ConfigureTap(LIS2DUX12_TAP_ON_Z, /*peak_ths*/ 6,
                            count == 1, count == 2, count == 3)) {
        imu_unlock();
        return -2;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    g_imu.ClearWakeUpInterrupt();           // drop any event latched during setup
    imu_unlock();
    return 0;
}
// Returns latched IMU wake source from ALL_INT_SRC (0x24), raw read (no init/reset):
//   0 = none, 1 = motion (wu_ia), 2 = single_tap, 3 = double_tap, 4 = triple_tap, -1 = no answer.
extern "C" int sentai_power_motion_latched(void) {
    static const uint8_t kAddrs[] = {0x19, 0x18};
    for (uint8_t a : kAddrs) {
        uint8_t v = 0;
        if (imu_i2c_xfer(a, kLPI2C_Read, 0x24 /* ALL_INT_SRC */, &v, 1) == 0) {
            if (v & 0x10u) return 4;  // triple_tap_all
            if (v & 0x08u) return 3;  // double_tap_all
            if (v & 0x04u) return 2;  // single_tap_all
            if (v & 0x02u) return 1;  // wu_ia_all
            return 0;
        }
    }
    return -1;
}
// Sound: T5838 Always-Active-Detection; WAKE -> Q1 -> WAKEUP pin.
//   40..87 dB: AAD-D2 digital smart adaptive mode (clockless internal oscillator;
//              adaptive noise floor + 9 dB relative jump, 10 ms pulse filter;
//              distinguishes claps/voice from steady ambient noise).
//   88..95 dB: AAD-A analog mode (~20 uA ultra-low-power parking when IMU-only wake is armed).
extern "C" int sentai_power_arm_sound(int db) {
    sentai_mic_stop();                       // PDM must be stopped before the AAD mode set
    if (!g_t5838_aad.Init()) {
        g_t5838_aad.RestorePdmClk();
        return -1;
    }
    if (db < 40) db = 40;
    if (db > 95) db = 95;
    if (db <= 87) {
        static const coralmicro::T5838AadDFloor kFloors[11] = {
            coralmicro::kT5838AadDFloor40dB,
            coralmicro::kT5838AadDFloor45dB,
            coralmicro::kT5838AadDFloor50dB,
            coralmicro::kT5838AadDFloor55dB,
            coralmicro::kT5838AadDFloor60dB,
            coralmicro::kT5838AadDFloor65dB,
            coralmicro::kT5838AadDFloor70dB,
            coralmicro::kT5838AadDFloor75dB,
            coralmicro::kT5838AadDFloor80dB,
            coralmicro::kT5838AadDFloor85dB,
            coralmicro::kT5838AadDFloor87dB,
        };
        static const coralmicro::T5838AadDAbsThr kAbsThrs[11] = {
            coralmicro::kT5838AadDAbsThr40dB,
            coralmicro::kT5838AadDAbsThr45dB,
            coralmicro::kT5838AadDAbsThr50dB,
            coralmicro::kT5838AadDAbsThr55dB,
            coralmicro::kT5838AadDAbsThr60dB,
            coralmicro::kT5838AadDAbsThr65dB,
            coralmicro::kT5838AadDAbsThr70dB,
            coralmicro::kT5838AadDAbsThr75dB,
            coralmicro::kT5838AadDAbsThr80dB,
            coralmicro::kT5838AadDAbsThr85dB,
            coralmicro::kT5838AadDAbsThr87dB,
        };
        int idx = (db >= 87) ? 10 : ((db - 40) / 5);
        if (idx < 0) idx = 0;
        if (idx > 10) idx = 10;
        const coralmicro::T5838AadDConf conf = {
            kFloors[idx],
            coralmicro::kT5838AadDRelPulseMin10ms,
            coralmicro::kT5838AadDAbsPulseMin10ms,
            kAbsThrs[idx],
            coralmicro::kT5838AadDRelThr9dB,
        };
        if (!g_t5838_aad.AadD2ModeSet(conf)) {
            g_t5838_aad.RestorePdmClk();
            return -2;
        }
        // T5838 AAD-D2 asserts WAKE (~200-500 ms) while its digital adaptive
        // noise-floor filter calibrates; wait (bounded) for calibration to
        // settle and WAKEUP (GPIO13.0) to return HIGH before power_off checks it.
        vTaskDelay(pdMS_TO_TICKS(300));
        for (int i = 0; i < 100; ++i) {
            if ((GPIO13->PSR & 1u) != 0u) break;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        return 0;
    }
    const coralmicro::T5838AadAConf conf = {coralmicro::kT5838AadALpf4_4kHz,
        static_cast<coralmicro::T5838AadAThr>(((db - 60) / 5) * 2)};
    if (!g_t5838_aad.AadAModeSet(conf)) {
        g_t5838_aad.RestorePdmClk();
        return -2;
    }
    return 0;
}
// Restore T5838 PDMCLK pad back to MIC_CLK when power_off() is refused or dry-run (HAL-H1).
extern "C" void sentai_power_restore_pdm_clk(void) {
    (void)g_t5838_aad.AadModeDisable();
    g_t5838_aad.RestorePdmClk();
}
// Disarm LIS2DUX12 wake-on-motion/tap when power_off() is refused or dry==1 (Slice 1).
extern "C" void sentai_power_disarm_imu(void) {
    if (!imu_lock(500u)) return;
    g_imu.DisableEvents();
    g_imu.ClearWakeUpInterrupt();
    imu_unlock();
}
