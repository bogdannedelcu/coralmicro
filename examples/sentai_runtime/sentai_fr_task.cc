// sentai_fr_task.cc — OP-S10-W13 worker side of the Flight Recorder.
//
// Owns the FreeRTOS task that drives `sentai_fr_drain_round()` at
// a fixed cadence (20 ms by default).  Lifecycle is start/stop only;
// the worker is a single thread, single state (running/stopped).  All
// channel state lives in sentai_fr.cc; this file knows nothing about
// pool sizes, slot formats, or sinks.
//
// Split rationale (mirrors sentai_safety vs sentai_safety_task):
//   - sentai_fr.cc           = "what does FR record + how is it queued"
//   - sentai_fr_task.cc (here) = "who turns the crank, on what cadence"
//
// =========================================================================
// SYSTEM MODEL  (per agent/embeded.md §A — fault/execution/recovery/safe)
// =========================================================================
// Fault model:
//   F1  task_start when already running       -> 0 idempotent
//   F2  xTaskCreate fails                     -> -1, stderr diagnostic
//   F3  task_stop when not running            -> 0 idempotent
//   F4  worker entry crashes / exits early    -> s_worker_alive flips,
//                                                 task_stop's bounded
//                                                 join returns within
//                                                 ≤ 1.5 s anyway
//
// Execution model:
//   - Single FreeRTOS task at tskIDLE_PRIORITY + 2 (same priority
//     class as crazy_rx + sentai_safety_task — proven to schedule).
//   - Periodic 20 ms vTaskDelay between drain rounds (no condition
//     variable / counting semaphore; producers do not wake the
//     worker — they just enqueue and return).
//   - Stack: configMINIMAL_STACK_SIZE * 4 (POSIX pthread frames are
//     larger than ARM; fopen/fwrite stacks can be deep).
//
// Recovery:
//   - All errors are LOCAL to a drain attempt and bumped into FR
//     channel stats (`writes_fail`).  Worker never aborts; the loop
//     just continues.  s_stop_flag is the ONLY exit path.
//
// Safe state:
//   - On task_stop: signal flag, do a final bounded drain pass so
//     queued items don't leak, then vTaskDelete(nullptr).

#include "sentai_fr.h"
#include "sentai_fr_task.h"
#include "sentai_log.h"

#include <stdio.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

// Internal helpers from sentai_fr.cc.
extern "C" void sentai_fr_internal_mu_init(void);
extern "C" void sentai_fr_internal_set_worker(void* handle);

namespace {

static constexpr uint32_t FR_POLL_MS       = 20;
static constexpr uint32_t FR_STOP_WAIT_MS  = 1500;  // bounded worker exit wait
static constexpr uint32_t FR_FINAL_DRAINS  = 16;    // bounded best-effort

#ifdef __arm__
static constexpr uint32_t kFrStackWords = 2048;     // 8 KiB in .sdram_bss (FR-C1)
#define SENTAI_FR_TASK_STACK_ATTR __attribute__((section(".sdram_bss,\"aw\",%nobits @")))
#else
static constexpr uint32_t kFrStackWords = configMINIMAL_STACK_SIZE * 4;
#define SENTAI_FR_TASK_STACK_ATTR
#endif

static StaticTask_t      s_task_tcb;
static StackType_t       s_task_stack[kFrStackWords] SENTAI_FR_TASK_STACK_ATTR;
static StaticSemaphore_t s_exit_sem_buf;
static SemaphoreHandle_t s_exit_sem     = nullptr;
static TaskHandle_t      s_task_handle  = nullptr;
static volatile bool     s_started      = false;
static volatile bool     s_stop_flag    = false;

void worker_main_loop_() {
    sentai_logf("sentai_fr", "worker START");
    uint32_t round         = 0;
    uint32_t total_drained = 0;
    while (!s_stop_flag) {
        vTaskDelay(pdMS_TO_TICKS(FR_POLL_MS));
        total_drained += sentai_fr_drain_round();
        ++round;
    }
    // Final drain on stop — bounded so we never lose items just
    // because task_stop was called fast, but we don't loop forever if
    // a sink is wedged.
    for (uint32_t i = 0; i < FR_FINAL_DRAINS; ++i) {
        if (sentai_fr_drain_round() == 0) break;
    }
    sentai_logf("sentai_fr", "worker STOP rounds=%u drained=%u",
                (unsigned)round, (unsigned)total_drained);
}

void worker_task_entry(void*) {
    sentai_fr_internal_set_worker((void*)xTaskGetCurrentTaskHandle());
    worker_main_loop_();
    sentai_fr_internal_set_worker(nullptr);
    if (s_exit_sem) xSemaphoreGive(s_exit_sem);
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" int sentai_fr_task_start(void) {
    if (s_started) return 0;                          // F1
    sentai_fr_internal_mu_init();                     // arm per-channel locks
    if (!s_exit_sem) {
        s_exit_sem = xSemaphoreCreateBinaryStatic(&s_exit_sem_buf);
    }
    // Drain any stale token from a prior stop before spawning.
    while (xSemaphoreTake(s_exit_sem, 0) == pdTRUE) {}
    s_stop_flag = false;
    s_task_handle = xTaskCreateStatic(
        worker_task_entry,
        "sentai_fr",
        kFrStackWords,
        nullptr,
        tskIDLE_PRIORITY + 2,
        s_task_stack,
        &s_task_tcb);
    if (!s_task_handle) {                             // F2
        sentai_logf("sentai_fr", "xTaskCreateStatic FAIL");
        return -1;
    }
    s_started = true;
    return 0;
}

extern "C" int sentai_fr_task_stop(void) {
    if (!s_started) return 0;                         // F3
    s_stop_flag = true;
    // Bounded join via static exit semaphore (FR-H2).
    // On timeout, keep s_started = true and return -1 so a subsequent
    // start() can never spawn a duplicate concurrent worker sharing
    // s_task_tcb / s_task_stack.
    if (xSemaphoreTake(s_exit_sem, pdMS_TO_TICKS(FR_STOP_WAIT_MS)) != pdTRUE) {
        return -1;
    }
    // Let the exiting worker finish vTaskDelete(nullptr) before its static
    // TCB/stack can be reused by a subsequent task_start().
    vTaskDelay(pdMS_TO_TICKS(2));
    s_task_handle = nullptr;
    s_started     = false;
    return 0;
}
