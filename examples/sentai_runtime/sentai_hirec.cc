// sentai_hirec.cc -- EXP-s287 debug recorder: 320x240 luma frames of both cameras to the SD card.
//
// Purpose: dense, time-stamped image + pose records for tuning the mapping algorithms on the host.
// Debug tool, off by default; it is not part of any flight function.
//
// Data flow (event first, no polling):
//   PrepTask (producer)  sentai_hirec_offer(): every div-th frame of each camera is copied into the
//                        bank being filled, stamped with the tick and the PX4 pose held at that moment.
//                        A full bank is handed over and the semaphore is given.  Never blocks; when both
//                        banks are busy the frame is dropped and counted.
//   sentai_hirec task    blocks on the semaphore, writes one file per bank (<= 1 MiB, the size the HTTP
//                        file server can return in one piece) and releases the bank.
// File: <dir>/<nnnnn>.bin = up to kPerBank records of {sentai_hirec_hdr_t (96 B), 76 800 B luma}.
//
// Fault model:
//   F1 start while running             -> 0, nothing changes
//   F2 task cannot be created          -> -2, recorder stays off
//   F3 directory name too long / null  -> -1
//   F4 SD write fails                  -> bank released, write_errors++, recording continues
//   F5 both banks busy (card too slow) -> frame dropped, drops++
//   F6 stop with a write in flight     -> waits at most kStopWaitMs, returns -3 if still pending
//   F7 no heap for the two banks       -> -4, recorder stays off
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/semphr.h"
#include "third_party/freertos_kernel/include/task.h"

#include "sentai_link.h"

extern "C" int sentai_fs_write(const char* path, const uint8_t* buf, int size);

namespace {

constexpr int kW = 320, kH = 240;
constexpr int kPerBank = 12;                       // 12 x 76 896 B = 922 752 B per file (< 1 MiB)
constexpr uint32_t kStackWords = 2048;
constexpr uint32_t kStopWaitMs = 4000;

struct __attribute__((packed)) sentai_hirec_hdr_t {
    uint32_t magic;            // 'HREC'
    uint16_t version;          // 1
    uint8_t cam;
    uint8_t pose_ok;           // sentai_link_get_pose() result
    uint32_t seq;              // 80x60 snapshot sequence of the same frame
    uint32_t tick_ms;          // tick when the frame was handed to the recorder
    uint16_t w, h;
    float pose[14];            // x y z vx vy vz roll pitch yaw rel_alt amsl home_x home_y home_z
    uint32_t pose_t_ms;        // tick of the last LOCAL_POSITION update held by the link
    uint32_t frame_no;         // running count of frames offered for this camera (before decimation)
    uint8_t reserved[12];
};
static_assert(sizeof(sentai_hirec_hdr_t) == 96, "record header is 96 bytes");
constexpr int kRecBytes = static_cast<int>(sizeof(sentai_hirec_hdr_t)) + kW * kH;

// The two banks (1.85 MB) do not fit into the static SDRAM budget; they are taken from the newlib heap
// (13 MB, almost all free) at the first start and kept for the life of the firmware (never freed).
uint8_t* s_bank[2] = {nullptr, nullptr};
StackType_t s_stack[kStackWords] __attribute__((section(".sdram_bss")));
StaticTask_t s_tcb;
StaticSemaphore_t s_sem_buf;
SemaphoreHandle_t s_sem = nullptr;
TaskHandle_t s_task = nullptr;

volatile uint32_t s_active = 0;
volatile uint32_t s_pending[2] = {0, 0};           // 1 = handed to the writer
volatile uint32_t s_bank_count[2] = {0, 0};        // records in a handed bank
volatile uint32_t s_bank_file[2] = {0, 0};         // file number of a handed bank
uint32_t s_fill = 0, s_fill_n = 0, s_next_file = 0, s_div = 3;
uint32_t s_frame_no[2] = {0, 0};
char s_dir[48] = "/log/hr";

volatile uint32_t s_records = 0, s_drops = 0, s_files = 0, s_write_errors = 0, s_write_ms_max = 0, s_write_ms_sum = 0;

void hand_over_fill_bank() {
    __atomic_store_n(&s_bank_count[s_fill], s_fill_n, __ATOMIC_RELEASE);
    __atomic_store_n(&s_bank_file[s_fill], s_next_file++, __ATOMIC_RELEASE);
    __atomic_store_n(&s_pending[s_fill], 1u, __ATOMIC_RELEASE);
    s_fill ^= 1u;
    s_fill_n = 0;
    (void)xSemaphoreGive(s_sem);                   // already given is fine: the writer scans both banks
}

void write_bank(uint32_t b) {
    char path[80];
    const uint32_t n = __atomic_load_n(&s_bank_count[b], __ATOMIC_ACQUIRE);
    const int len = snprintf(path, sizeof(path), "%s/%05u.bin", s_dir,
                             static_cast<unsigned>(__atomic_load_n(&s_bank_file[b], __ATOMIC_ACQUIRE)));
    if (n > 0u && len > 0 && len < static_cast<int>(sizeof(path))) {
        const TickType_t t0 = xTaskGetTickCount();
        const int ok = sentai_fs_write(path, s_bank[b], static_cast<int>(n) * kRecBytes);
        const uint32_t ms = static_cast<uint32_t>((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS);
        if (ok == 1) { s_files = s_files + 1u; s_write_ms_sum = s_write_ms_sum + ms; }
        else { s_write_errors = s_write_errors + 1u; }
        if (ms > s_write_ms_max) s_write_ms_max = ms;
    }
    __atomic_store_n(&s_pending[b], 0u, __ATOMIC_RELEASE);
}

void writer_task(void*) {
    for (;;) {
        (void)xSemaphoreTake(s_sem, pdMS_TO_TICKS(1000));
        for (int pass = 0; pass < 2; ++pass) {     // at most both banks per wake-up, older file first
            const uint32_t p0 = __atomic_load_n(&s_pending[0], __ATOMIC_ACQUIRE);
            const uint32_t p1 = __atomic_load_n(&s_pending[1], __ATOMIC_ACQUIRE);
            if (!p0 && !p1) break;
            uint32_t b = p0 ? 0u : 1u;
            if (p0 && p1 && s_bank_file[1] < s_bank_file[0]) b = 1u;
            write_bank(b);
        }
    }
}

}  // namespace

extern "C" {

// Start recording into `dir` (must exist), keeping every `div`-th frame of each camera.
int sentai_hirec_start(const char* dir, int div) {
    if (!dir || strlen(dir) == 0 || strlen(dir) >= sizeof(s_dir)) return -1;
    if (__atomic_load_n(&s_active, __ATOMIC_ACQUIRE) != 0u) return 0;
    if (!s_sem) s_sem = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    if (!s_task && s_sem) {
        s_task = xTaskCreateStatic(writer_task, "sentai_hirec", kStackWords, nullptr,
                                   tskIDLE_PRIORITY + 2, s_stack, &s_tcb);
    }
    if (!s_task || !s_sem) return -2;
    for (int b = 0; b < 2; ++b) {
        if (!s_bank[b]) s_bank[b] = static_cast<uint8_t*>(malloc(static_cast<size_t>(kPerBank) * kRecBytes));
        if (!s_bank[b]) return -4;
    }
    strncpy(s_dir, dir, sizeof(s_dir) - 1);
    s_dir[sizeof(s_dir) - 1] = '\0';
    s_div = (div < 1) ? 1u : static_cast<uint32_t>(div);
    s_fill = 0; s_fill_n = 0; s_next_file = 0;
    s_frame_no[0] = s_frame_no[1] = 0;
    s_records = 0; s_drops = 0; s_files = 0; s_write_errors = 0; s_write_ms_max = 0; s_write_ms_sum = 0;
    __atomic_store_n(&s_pending[0], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&s_pending[1], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&s_active, 1u, __ATOMIC_RELEASE);
    return 0;
}

// Stop, flush the partly filled bank and wait (bounded) for the writer.  0 = all written.
int sentai_hirec_stop(void) {
    if (__atomic_load_n(&s_active, __ATOMIC_ACQUIRE) == 0u) return 0;
    __atomic_store_n(&s_active, 0u, __ATOMIC_RELEASE);
    vTaskDelay(pdMS_TO_TICKS(60));                 // let an offer() that is in progress finish
    if (s_fill_n > 0u && __atomic_load_n(&s_pending[s_fill], __ATOMIC_ACQUIRE) == 0u) hand_over_fill_bank();
    for (uint32_t waited = 0; waited < kStopWaitMs; waited += 20u) {
        if (!__atomic_load_n(&s_pending[0], __ATOMIC_ACQUIRE) && !__atomic_load_n(&s_pending[1], __ATOMIC_ACQUIRE)) return 0;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return -3;
}

// Called by PrepTask for every 320x240 luma frame it produced.  Never blocks.
void sentai_hirec_offer(int cam, uint32_t seq, const uint8_t* luma) {
    if (cam < 0 || cam > 1 || !luma) return;
    if (__atomic_load_n(&s_active, __ATOMIC_ACQUIRE) == 0u) return;
    const uint32_t fn = s_frame_no[cam]++;
    if ((fn % s_div) != 0u) return;
    if (__atomic_load_n(&s_pending[s_fill], __ATOMIC_ACQUIRE) != 0u) {   // both banks are with the writer
        s_drops = s_drops + 1u;
        return;
    }
    uint8_t* rec = &s_bank[s_fill][s_fill_n * static_cast<uint32_t>(kRecBytes)];
    sentai_hirec_hdr_t h;
    memset(&h, 0, sizeof(h));
    sentai_link_pose_t p;
    memset(&p, 0, sizeof(p));
    h.magic = 0x43455248u; h.version = 1; h.cam = static_cast<uint8_t>(cam);
    h.pose_ok = static_cast<uint8_t>(sentai_link_get_pose(&p) == 1 ? 1 : 0);
    h.seq = seq;
    h.tick_ms = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    h.w = kW; h.h = kH;
    const float pose[14] = {p.x, p.y, p.z, p.vx, p.vy, p.vz, p.roll, p.pitch, p.yaw,
                            p.rel_alt, p.amsl, p.home_x, p.home_y, p.home_z};
    memcpy(h.pose, pose, sizeof(pose));
    h.pose_t_ms = p.t_ms;
    h.frame_no = fn;
    memcpy(rec, &h, sizeof(h));
    memcpy(rec + sizeof(h), luma, static_cast<size_t>(kW) * kH);
    s_records = s_records + 1u;
    if (++s_fill_n >= static_cast<uint32_t>(kPerBank)) hand_over_fill_bank();
}

// out[0..6] = active, records, drops, files, write_errors, mean write ms, max write ms
void sentai_hirec_stats(uint32_t* out7) {
    if (!out7) return;
    out7[0] = __atomic_load_n(&s_active, __ATOMIC_ACQUIRE);
    out7[1] = s_records; out7[2] = s_drops; out7[3] = s_files; out7[4] = s_write_errors;
    out7[5] = (s_files > 0u) ? (s_write_ms_sum / s_files) : 0u;
    out7[6] = s_write_ms_max;
}

}  // extern "C"
