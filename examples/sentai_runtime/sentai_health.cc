/*
 * SentAI Subsystem Health Monitoring - Implementation
 */

#include "sentai_health.h"
#include "sentai_error.h"

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

#include <stdio.h>
#include <string.h>

// ===================== Static Data =====================

// Health records for all subsystems
static HealthRecord_t s_health[SUBSYS_COUNT];
// Consecutive successes per subsystem for recovery hysteresis (HLT-H1)
static uint32_t s_consec_ok[SUBSYS_COUNT];

// Mutex for thread-safe access
static SemaphoreHandle_t s_health_mutex = nullptr;

// System mode cache
static volatile SystemMode_t s_system_mode = SYS_MODE_BOOTING;

// Names (shortened to save flash)
static const char s_states[] = "HLTY\0DEGD\0FLTD\0RCVR\0N/A";  // 4-char state ids
static const char* const s_subsys_names[] = {
    "lk", "ms", "cz", "dt", "ht", "rp", "au", "sl", "cl"  // 2-char subsystem ids
};

// ===================== Internal Functions =====================

static void update_subsys_state(SubsystemId_t subsys) {
    HealthRecord_t* rec = &s_health[subsys];
    
    // State machine transitions based on consecutive failures
    switch (rec->state) {
        case HEALTH_HEALTHY:
            if (rec->consecutive_fails >= HEALTH_DEGRADE_THRESHOLD) {
                rec->state = HEALTH_DEGRADED;
                rec->degraded_entries++;
            }
            break;
            
        case HEALTH_DEGRADED:
            if (rec->consecutive_fails >= HEALTH_FAULT_THRESHOLD) {
                rec->state = HEALTH_FAULTED;
                rec->fault_entries++;
            } else if (rec->consecutive_fails == 0 &&
                       s_consec_ok[subsys] >= HEALTH_RECOVER_SUCCESS) {
                // Recovery hysteresis: require HEALTH_RECOVER_SUCCESS consecutive
                // successes before returning to HEALTHY (HLT-H1).
                rec->state = HEALTH_HEALTHY;
            }
            break;
            
        case HEALTH_FAULTED:
            // Requires explicit recovery trigger
            break;
            
        case HEALTH_RECOVERING:
            if (rec->consecutive_fails == 0 &&
                s_consec_ok[subsys] >= HEALTH_RECOVER_SUCCESS) {
                rec->state = HEALTH_HEALTHY;
            } else if (rec->consecutive_fails >= HEALTH_DEGRADE_THRESHOLD) {
                rec->state = HEALTH_FAULTED;
                rec->fault_entries++;
            }
            break;
            
        case HEALTH_UNAVAILABLE:
            // Requires explicit enable
            break;
    }
}

static void update_system_mode(void) {
    // Keep RECOVERY sticky and protect BOOTING until sentai_health_boot_complete() (HLT-H1).
    if (s_system_mode == SYS_MODE_RECOVERY || s_system_mode == SYS_MODE_BOOTING) {
        return;
    }
    int faulted_count = 0;
    int degraded_count = 0;
    int healthy_count = 0;
    
    for (int i = 0; i < SUBSYS_COUNT; i++) {
        switch (s_health[i].state) {
            case HEALTH_HEALTHY:
                healthy_count++;
                break;
            case HEALTH_DEGRADED:
            case HEALTH_RECOVERING:
                degraded_count++;
                break;
            case HEALTH_FAULTED:
                faulted_count++;
                break;
            case HEALTH_UNAVAILABLE:
                // Don't count - not enabled
                break;
        }
    }
    
    // Critical subsystems for safe mode decision
    // If REPL and HTTP both faulted → SAFE_MODE
    int critical_faulted = 0;
    if (s_health[SUBSYS_REPL].state == HEALTH_FAULTED) critical_faulted++;
    if (s_health[SUBSYS_HTTP].state == HEALTH_FAULTED) critical_faulted++;
    
    if (critical_faulted >= 2) {
        s_system_mode = SYS_MODE_SAFE;
    } else if (faulted_count > 0 || degraded_count >= 2) {
        s_system_mode = SYS_MODE_DEGRADED;
    } else {
        s_system_mode = SYS_MODE_NORMAL;
    }
}

// ===================== Public API =====================

void sentai_health_init(void) {
    // Create mutex
    s_health_mutex = xSemaphoreCreateMutex();
    
    // Initialize all subsystems as unavailable
    for (int i = 0; i < SUBSYS_COUNT; i++) {
        memset(&s_health[i], 0, sizeof(HealthRecord_t));
        s_health[i].state = HEALTH_UNAVAILABLE;
        s_consec_ok[i] = 0;
    }
    
    s_system_mode = SYS_MODE_BOOTING;
}

void sentai_health_success(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return;
    if (!s_health_mutex) return;  // Not initialized yet

    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        // Health update dropped — mutex held > 10 ms (priority inversion or long CS).
        SERR_LOG(SERR_SYS_ASSERT, (uint32_t)subsys);
        return;
    }
    HealthRecord_t* rec = &s_health[subsys];

    // If was unavailable, transition to healthy
    if (rec->state == HEALTH_UNAVAILABLE) {
        rec->state = HEALTH_HEALTHY;
    }

    rec->success_count++;
    rec->consecutive_fails = 0;
    s_consec_ok[subsys]++;
    rec->last_success_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

    update_subsys_state(subsys);
    update_system_mode();

    xSemaphoreGive(s_health_mutex);
}

void sentai_health_fail(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return;
    if (!s_health_mutex) return;  // Not initialized yet

    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        SERR_LOG(SERR_SYS_ASSERT, (uint32_t)subsys);
        return;
    }
    HealthRecord_t* rec = &s_health[subsys];

    // If was unavailable, transition to degraded (first fail means something is running)
    if (rec->state == HEALTH_UNAVAILABLE) {
        rec->state = HEALTH_DEGRADED;
    }

    rec->fail_count++;
    rec->consecutive_fails++;
    s_consec_ok[subsys] = 0;

    update_subsys_state(subsys);
    update_system_mode();

    xSemaphoreGive(s_health_mutex);
}

void sentai_health_timeout(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return;
    if (!s_health_mutex) return;  // Not initialized yet

    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        SERR_LOG(SERR_SYS_ASSERT, (uint32_t)subsys);
        return;
    }
    HealthRecord_t* rec = &s_health[subsys];

    // If was unavailable, transition to degraded
    if (rec->state == HEALTH_UNAVAILABLE) {
        rec->state = HEALTH_DEGRADED;
    }

    rec->timeout_count++;
    rec->consecutive_fails++;
    s_consec_ok[subsys] = 0;

    update_subsys_state(subsys);
    update_system_mode();

    xSemaphoreGive(s_health_mutex);
}

const HealthRecord_t* sentai_health_get(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return nullptr;
    return &s_health[subsys];
}

SystemMode_t sentai_health_system_mode(void) {
    return s_system_mode;
}

const char* sentai_health_state_name(HealthState_t state) {
    if (state > HEALTH_UNAVAILABLE) return "?";
    return &s_states[(int)state * 5];  // 4 chars + null each
}

const char* sentai_health_subsys_name(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return "unknown";
    return s_subsys_names[(int)subsys];
}

void sentai_health_set_unavailable(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return;
    if (!s_health_mutex) return;  // Not initialized yet
    
    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s_health[subsys].state = HEALTH_UNAVAILABLE;
        s_consec_ok[subsys] = 0;
        update_system_mode();
        xSemaphoreGive(s_health_mutex);
    }
}

void sentai_health_set_recovering(SubsystemId_t subsys) {
    if (subsys >= SUBSYS_COUNT) return;
    if (!s_health_mutex) return;  // Not initialized yet
    
    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s_health[subsys].state = HEALTH_RECOVERING;
        s_health[subsys].consecutive_fails = 0;
        s_consec_ok[subsys] = 0;
        update_system_mode();
        xSemaphoreGive(s_health_mutex);
    }
}

int sentai_health_summary(char* buf, int buf_size) {
    if (!buf || buf_size < 1) return 0;
    
    int pos = 0;
    int remaining = buf_size - 1; // Leave room for null terminator
    
    // System mode (compact)
    static const char mode_ids[] = "BNDSR?";  // Boot/Normal/Degrad/Safe/Recovery/?
    int n = snprintf(buf + pos, remaining, "M:%c\n", mode_ids[s_system_mode <= SYS_MODE_RECOVERY ? s_system_mode : 5]);
    if (n > 0 && n < remaining) { pos += n; remaining -= n; }
    
    // Per-subsystem summary (compact: name:state:ok:fail:to)
    for (int i = 0; i < SUBSYS_COUNT && remaining > 0; i++) {
        const HealthRecord_t* rec = &s_health[i];
        n = snprintf(buf + pos, remaining, "%s:%s:%lu:%lu:%lu\n",
                     s_subsys_names[i],
                     &s_states[(int)rec->state * 5],
                     (unsigned long)rec->success_count,
                     (unsigned long)rec->fail_count,
                     (unsigned long)rec->timeout_count);
        if (n > 0 && n < remaining) { pos += n; remaining -= n; }
    }
    
    buf[pos] = '\0';
    return pos;
}

void sentai_health_boot_complete(void) {
    // Phase 8.4 / HLT-H1: Unconditionally clear SRC_GPR1 boot-attempt counter.
    // Never gate anti-brick counter clearing on a mutex take.
    SRC_SetGeneralPurposeRegister(SRC, kSRC_GeneralPurposeRegister1, 0);

    if (!s_health_mutex) return;
    
    if (xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        // Mark REPL as healthy since it just started
        if (s_health[SUBSYS_REPL].state == HEALTH_UNAVAILABLE) {
            s_health[SUBSYS_REPL].state = HEALTH_HEALTHY;
            s_health[SUBSYS_REPL].success_count = 1;
            s_consec_ok[SUBSYS_REPL] = 1;
            s_health[SUBSYS_REPL].last_success_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
        }
        
        // Transition from BOOTING to appropriate mode (keep RECOVERY sticky).
        if (s_system_mode == SYS_MODE_BOOTING) {
            s_system_mode = SYS_MODE_NORMAL;
            update_system_mode();
        }
        
        xSemaphoreGive(s_health_mutex);
    }
}

// ===================== Peripheral presence + STAT LED code ======================
// Static task, no heap.  Pattern (50 ms steps): for each missing peripheral
// in code order: N x (150 ms on, 150 ms off), then 1 s off; after the last
// code 2 s off; repeat while the window is open (kLedWindowMs).  Nothing
// missing: 3 x 80 ms flashes once.  The window (re)opens on boot and whenever
// a peripheral is newly reported missing, so a camera found missing at
// camera.init() minutes after boot is signalled too.
#include "libs/base/led.h"
namespace {
volatile uint32_t s_periph_missing = 0;
volatile uint32_t s_periph_known   = 0;
volatile TickType_t s_led_window_end = 0;
volatile uint32_t s_led_window_open = 0;
volatile uint32_t s_led_ok_pending  = 0;
constexpr uint32_t kLedWindowMs = 60000;
StaticTask_t s_led_tcb;
__attribute__((section(".sdram_bss"))) StackType_t s_led_stack[512];
TaskHandle_t s_led_task = nullptr;

inline void led(bool on) { coralmicro::LedSet(coralmicro::Led::kStatus, on); }
inline bool window_open_locked(TickType_t now) {
    if (s_led_window_open && (int32_t)(s_led_window_end - now) <= 0) {
        s_led_window_open = 0;
    }
    return s_led_window_open != 0;
}
inline bool window_open() {
    taskENTER_CRITICAL();
    bool open = window_open_locked(xTaskGetTickCount());
    taskEXIT_CRITICAL();
    return open;
}
// Sleep in 50 ms slices so a newly reported fault restarts the pattern promptly.
void led_wait(uint32_t ms) {
    while (ms) { uint32_t d = ms > 50 ? 50 : ms; vTaskDelay(pdMS_TO_TICKS(d)); ms -= d; }
}
void led_task(void*) {
    for (;;) {
        bool ok_flash = false;
        bool open = false;
        uint32_t mask = 0;
        taskENTER_CRITICAL();
        if (s_led_ok_pending) {
            s_led_ok_pending = 0;
            ok_flash = true;
        }
        open = window_open_locked(xTaskGetTickCount());
        mask = s_periph_missing;
        taskEXIT_CRITICAL();

        if (ok_flash) {
            for (int i = 0; i < 3; ++i) { led(true); led_wait(80); led(false); led_wait(120); }
        }
        if (!open || mask == 0) { led(false); vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        for (uint32_t id = 1; id < PERIPH_COUNT && window_open(); ++id) {
            if (!(mask & (1u << id))) continue;
            for (uint32_t n = 0; n < id; ++n) { led(true); led_wait(150); led(false); led_wait(150); }
            led_wait(1000);
        }
        led_wait(2000);
    }
}
}  // namespace

void sentai_health_periph(PeripheralId_t id, int present) {
    if (id <= 0 || id >= PERIPH_COUNT) return;
    const uint32_t bit = 1u << id;
    bool newly = false;
    taskENTER_CRITICAL();
    s_periph_known |= bit;
    if (present) {
        s_periph_missing &= ~bit;
    } else {
        newly = (s_periph_missing & bit) == 0;
        s_periph_missing |= bit;
        if (newly) {
            s_led_window_end = xTaskGetTickCount() + pdMS_TO_TICKS(kLedWindowMs);
            s_led_window_open = 1;
        }
    }
    taskEXIT_CRITICAL();
    if (newly) {
        SERR_LOG(SERR_SYS_PERIPH_MISSING, (uint32_t)id);
    }
}
uint32_t sentai_health_periph_missing_mask(void) {
    taskENTER_CRITICAL();
    uint32_t v = s_periph_missing;
    taskEXIT_CRITICAL();
    return v;
}
uint32_t sentai_health_periph_known_mask(void) {
    taskENTER_CRITICAL();
    uint32_t v = s_periph_known;
    taskEXIT_CRITICAL();
    return v;
}
uint32_t sentai_health_led_remaining_ms(void) {
    uint32_t rem_ms = 0;
    taskENTER_CRITICAL();
    TickType_t now = xTaskGetTickCount();
    if (s_led_window_open) {
        int32_t diff = (int32_t)(s_led_window_end - now);
        if (diff > 0) {
            rem_ms = (uint32_t)diff * (uint32_t)portTICK_PERIOD_MS;
        } else {
            s_led_window_open = 0;
        }
    }
    taskEXIT_CRITICAL();
    return rem_ms;
}
void sentai_health_led_start(void) {
    if (s_led_task) return;
    taskENTER_CRITICAL();
    if (s_periph_missing == 0) {
        s_led_ok_pending = 1;
    } else {
        s_led_window_end = xTaskGetTickCount() + pdMS_TO_TICKS(kLedWindowMs);
        s_led_window_open = 1;
    }
    taskEXIT_CRITICAL();
    s_led_task = xTaskCreateStatic(led_task, "health_led", 512, nullptr, tskIDLE_PRIORITY + 1,
                                   s_led_stack, &s_led_tcb);
}

int sentai_health_is_safe_mode(void) {
    return s_system_mode == SYS_MODE_SAFE;
}

void sentai_health_set_recovery_mode(void) {
    // Recovery mode is anti-brick: always latch even if mutex is unavailable (HLT-H1).
    if (s_health_mutex && xSemaphoreTake(s_health_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s_system_mode = SYS_MODE_RECOVERY;
        xSemaphoreGive(s_health_mutex);
    } else {
        s_system_mode = SYS_MODE_RECOVERY;
    }
}
