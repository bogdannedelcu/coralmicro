/*
 * Copyright 2022 Google LLC
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "libs/tpu/edgetpu_executable.h"

#include <cstring>

#include "tensorflow/lite/micro/kernels/kernel_util.h"
#ifdef SENTAI_PLATFORM_SIM
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#endif

// ---------------------------------------------------------------------------
// sentai: per-Invoke USB wire-byte counters.
// ---------------------------------------------------------------------------
// Accumulate bytes sent/received via the three USB paths so we can audit
// the actual per-Invoke traffic from Python (sentai.pipeline.wire_stats()).
// An earlier experimental host-side descriptor cache was removed after it
// was verified that our YOLO model is compiled with edgetpu_compiler's
// parameter-caching option (MultiExecutable with a PARAMETER_CACHING +
// an EXECUTION_ONLY embedded executable).  EdgeTpuManager::Invoke
// (edgetpu_manager.cc:169-188) already skips re-uploading parameters on
// subsequent frames for the same token — the 58 ms / Invoke we measure
// is already on the cached path.  The stubs below stay as no-ops so any
// old Python code calling pipeline.desc_cache*() keeps working.
// Host-side descriptor cache.  RESTORED 2026-04-22 — previously
// removed on the theory that `parameter_caching_exe` already covers
// the param side, but that analysis ignored that this cache ALSO
// skips the instruction-upload path on subsequent invokes of the
// same Executable instance with the same ParameterCachingToken.
// Instructions on our YOLO 512 model are ~371 KB / invoke × 2 sends
// = ~4.6 ms of USB time per invoke.  Skipping them on cache-hit is
// a straight win — the TPU instruction FIFO holds the last uploaded
// stream until explicitly invalidated (e.g. on model load).
//
// Enable via a TPU runtime binding (OFF by default so
// the behaviour is opt-in and easy to A/B).  sentai_tpu_desc_cache_
// invalidate() is called from sentai_load_model (sentai_slow_bridge.cc)
// to clear the cache key when a new model is loaded — a new
// (this, token) identity forces a full fresh upload.
// sentai 2026-11-01: per-node-input source pointer override consumed by
// Invoke() when sending input activations (see the comment there).  Set and
// cleared by the sentai_tpu_invoke_with_input* wrappers around Invoke().
extern "C" uint8_t* volatile g_sentai_tpu_input_override[4] = {nullptr, nullptr, nullptr, nullptr};
extern "C" volatile int g_sentai_tpu_desc_cache_enabled = 0;   // default OFF
extern "C" volatile uint32_t g_sentai_tpu_desc_cache_sent_params = 0;
extern "C" volatile uint32_t g_sentai_tpu_desc_cache_sent_ins    = 0;
extern "C" volatile uint32_t g_sentai_tpu_desc_cache_skip_params = 0;
extern "C" volatile uint32_t g_sentai_tpu_desc_cache_skip_ins    = 0;
static uint64_t    g_sentai_tpu_desc_cache_token = 0;
static const void* g_sentai_tpu_desc_cache_exe   = nullptr;
static void sentai_tpu_loop_on_model_change(void);
extern "C" void sentai_tpu_desc_cache_invalidate(void) {
    g_sentai_tpu_desc_cache_token = 0;
    g_sentai_tpu_desc_cache_exe   = nullptr;
    sentai_tpu_loop_on_model_change();   // EXP-s274: model (re)load / recover
}
extern "C" int sentai_tpu_desc_cache_get(void) {
    return g_sentai_tpu_desc_cache_enabled ? 1 : 0;
}
extern "C" void sentai_tpu_desc_cache_set(int enabled) {
    g_sentai_tpu_desc_cache_enabled = enabled ? 1 : 0;
    sentai_tpu_desc_cache_invalidate();
}
extern "C" void sentai_tpu_desc_cache_stats_reset(void) {
    g_sentai_tpu_desc_cache_sent_params = 0;
    g_sentai_tpu_desc_cache_sent_ins = 0;
    g_sentai_tpu_desc_cache_skip_params = 0;
    g_sentai_tpu_desc_cache_skip_ins = 0;
}
extern "C" uint32_t sentai_tpu_desc_cache_stats(uint32_t* out,
                                                uint32_t max_words) {
    if (!out || max_words < 5) return 5;
    out[0] = (uint32_t)sentai_tpu_desc_cache_get();
    out[1] = g_sentai_tpu_desc_cache_sent_params;
    out[2] = g_sentai_tpu_desc_cache_sent_ins;
    out[3] = g_sentai_tpu_desc_cache_skip_params;
    out[4] = g_sentai_tpu_desc_cache_skip_ins;
    return 5;
}

// ---------------------------------------------------------------------------
// EXP-s274 / OP-S10-W24-T13 -- instructions once (scalar-core loop).
//
// The looped execution bitstream is built OFF-board (tinycoral coral/loop.py,
// experiments/s274_tpu_instruction_loop/make_loop_blobs.py): the compiled
// program's body wrapped in a scalar-core loop of N iterations (+4 words, both
// sync_init and scsync_init inside the body).  Uploaded with the first frame of
// a batch; frames 1..N-1 send only the input DMAs and read the outputs; the
// completion interrupt (sc_int_0) comes once, after frame N-1.
//
// Arming is size-keyed: the loop applies only to an executable whose
// instruction bitstream is exactly (looped size - 64 B) -- the parameter-caching
// executable and any other model are untouched.  FAIL-SAFE: any invoke failure
// while armed DISARMS the loop (n = 0) and sets the dirty flag -- the TPU
// program is then out of step with the host and the model must be reloaded
// (tpu.recover / tpu.load) before the next invoke.  OFF by default.
extern "C" volatile int g_sentai_tpu_loop_n = 0;
extern "C" volatile uint32_t g_sentai_tpu_nohint_diag[16] = {0};           // 0 = off
static uint8_t s_loop_prog[16384 * 16]
    __attribute__((aligned(32), section(".sdram_bss")));
static uint32_t s_loop_size = 0;
static int      s_loop_k = 0;          // frames done in the current batch
static int      s_loop_inflight = 0;   // 1 between Invoke entry and success
extern "C" volatile uint32_t g_sentai_tpu_loop_stats[8] = {0};
// [0] batches started [1] frames [2] ins bytes skipped (KB) [3] events skipped
// [4] disarms on failure [5] dirty [6] k [7] last fail code
extern "C" int sentai_tpu_loop_arm(const uint8_t* prog, uint32_t size, int n) {
    if (n < 0) return -1;
    if (n == 0) { g_sentai_tpu_loop_n = 0; return (s_loop_k != 0) ? 1 : 0; }
    if (!prog || size < 64 + 16 || size > sizeof(s_loop_prog) || (size % 16)) return -2;
    if (s_loop_k != 0) return -3;      // a batch is in flight on the TPU
    memcpy(s_loop_prog, prog, size);
    s_loop_size = size;
    s_loop_k = 0;
    g_sentai_tpu_loop_stats[5] = 0;
    g_sentai_tpu_loop_n = n;
    return 0;
}
extern "C" uint8_t* sentai_tpu_loop_buffer(uint32_t* cap) {
    if (cap) *cap = sizeof(s_loop_prog);
    return s_loop_prog;
}
extern "C" int sentai_tpu_loop_arm_inplace(uint32_t size, int n) {
    if (n <= 0 || size < 64 + 16 || size > sizeof(s_loop_prog) || (size % 16)) return -2;
    if (s_loop_k != 0) return -3;
    s_loop_size = size; s_loop_k = 0; g_sentai_tpu_loop_stats[5] = 0;
    g_sentai_tpu_loop_n = n;
    return 0;
}
// Called on model (re)load and TPU recover (via desc_cache_invalidate).  If a
// batch was in flight the TPU may still be inside the loop: disarm, so no
// later invoke silently relies on it.  Re-arm explicitly after the reload.
static void sentai_tpu_loop_on_model_change(void) {
    if (s_loop_k != 0) g_sentai_tpu_loop_stats[4]++;
    g_sentai_tpu_loop_n = 0;
    s_loop_k = 0; s_loop_inflight = 0; g_sentai_tpu_loop_stats[5] = 0;
}
extern "C" uint32_t sentai_tpu_loop_stats(uint32_t* out, uint32_t max_words, int reset) {
    if (reset) for (int i = 0; i < 5; ++i) g_sentai_tpu_loop_stats[i] = 0;
    g_sentai_tpu_loop_stats[6] = (uint32_t)s_loop_k;
    uint32_t n = 0;
    if (out && max_words >= 10) {
        out[n++] = (uint32_t)g_sentai_tpu_loop_n;
        out[n++] = s_loop_size;
        for (int i = 0; i < 8; ++i) out[n++] = g_sentai_tpu_loop_stats[i];
    }
    return n;
}

// ---------------------------------------------------------------------------
// Per-Invoke split-time counters (DWT cycles).  Exposed via
// sentai.tpu.perf_stats() so we can see *exactly* how the 30-ish ms
// per-invoke budget breaks down across {parameter upload, instruction
// upload, input upload, output read, event wait}.  Without this the
// only measurable unit is total invoke() time, which hides which USB
// leg is dominant and obscures where to optimize.
//
// cycles are cumulative-since-boot (or since *_reset); the Python
// wrapper prints a single-invoke delta by taking two snapshots.
extern "C" volatile uint32_t g_sentai_tpu_cyc_params = 0;
extern "C" volatile uint32_t g_sentai_tpu_cyc_ins    = 0;
extern "C" volatile uint32_t g_sentai_tpu_cyc_input  = 0;
extern "C" volatile uint32_t g_sentai_tpu_cyc_output = 0;
extern "C" volatile uint32_t g_sentai_tpu_cyc_event  = 0;
extern "C" volatile uint32_t g_sentai_tpu_n_params   = 0;
extern "C" volatile uint32_t g_sentai_tpu_n_ins      = 0;
extern "C" volatile uint32_t g_sentai_tpu_n_input    = 0;
extern "C" volatile uint32_t g_sentai_tpu_n_output   = 0;
extern "C" volatile uint32_t g_sentai_tpu_n_event    = 0;
extern "C" volatile uint32_t g_sentai_tpu_by_params  = 0;  // bytes accumulator
extern "C" volatile uint32_t g_sentai_tpu_by_ins     = 0;
extern "C" volatile uint32_t g_sentai_tpu_by_input   = 0;
extern "C" volatile uint32_t g_sentai_tpu_by_output  = 0;

extern "C" void sentai_tpu_perf_reset(void) {
  g_sentai_tpu_cyc_params = g_sentai_tpu_cyc_ins = 0;
  g_sentai_tpu_cyc_input  = g_sentai_tpu_cyc_output = g_sentai_tpu_cyc_event = 0;
  g_sentai_tpu_n_params   = g_sentai_tpu_n_ins = 0;
  g_sentai_tpu_n_input    = g_sentai_tpu_n_output = g_sentai_tpu_n_event = 0;
  g_sentai_tpu_by_params  = g_sentai_tpu_by_ins = 0;
  g_sentai_tpu_by_input   = g_sentai_tpu_by_output = 0;
}

// DWT cycle counter is already enabled elsewhere (flow_task_m4); SIM uses
// coarse FreeRTOS ticks because the POSIX backend has no Cortex DWT counter.
#ifndef SENTAI_PLATFORM_SIM
#include "fsl_common.h"
#endif
static inline uint32_t tpu_cyc(void) {
#ifdef SENTAI_PLATFORM_SIM
    return (uint32_t)xTaskGetTickCount();
#else
    return DWT->CYCCNT;
#endif
}

namespace {
int TensorDataTypeSize(platforms::darwinn::DataType data_type) {
  switch (data_type) {
    case platforms::darwinn::DataType_FIXED_POINT8:
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT8:
      return 1;
    case platforms::darwinn::DataType_FIXED_POINT16:
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT16:
      return 2;
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT32:
      return 4;
    case platforms::darwinn::DataType_BFLOAT:
      return 2;
    case platforms::darwinn::DataType_HALF:
      return 2;
    case platforms::darwinn::DataType_SINGLE:
      return 4;
    default:
      printf("Invalid DataType passed to TensorDataTypeSize().");
      return 0;
  }
}
}  // namespace

// EXP-s283: optional fast memory for the raw TPU output buffers.  The
// application may define this to return a 32-byte aligned region that the
// USB host controller can DMA into (sentai_runtime: 60 KB of OCRAM).  With
// the buffers on the SDRAM heap, Relayout of 36 KB cost 9 % CPU (EXP-s282).
// The weak default returns nullptr, so other applications keep the heap.
extern "C" __attribute__((weak)) uint8_t* coralmicro_tpu_output_pool(
    uint32_t* size_out) {
  if (size_out != nullptr) *size_out = 0u;
  return nullptr;
}

namespace coralmicro {

namespace {
// Bump allocator over the pool; space is reclaimed when the last pooled
// OutputLayer is destroyed.  Not thread-safe: executables are created and
// destroyed by model load / unload, which the caller serialises.
uint32_t g_out_pool_used = 0;
uint32_t g_out_pool_live = 0;

uint8_t* OutPoolAlloc(uint32_t bytes) {
  uint32_t pool_size = 0;
  uint8_t* const pool = coralmicro_tpu_output_pool(&pool_size);
  const uint32_t need = (bytes + 31u) & ~31u;
  if ((pool == nullptr) || (need == 0u) || (need > pool_size) ||
      (g_out_pool_used > pool_size - need)) {
    return nullptr;
  }
  uint8_t* const p = pool + g_out_pool_used;
  g_out_pool_used += need;
  g_out_pool_live += 1u;
  return p;
}

void OutPoolRelease() {
  if (g_out_pool_live > 0u) {
    g_out_pool_live -= 1u;
    if (g_out_pool_live == 0u) g_out_pool_used = 0u;
  }
}
}  // namespace

OutputLayer::OutputLayer(const platforms::darwinn::Layer* layer)
    : output_layer_(layer),
      active_tile_x_sizes_(std::make_unique<int[]>(layer->x_dim())) {
  const uint32_t bytes =
      layer->size_bytes() * layer->execution_count_per_inference();
  output_buffer_ = OutPoolAlloc(bytes);
  from_pool_ = (output_buffer_ != nullptr);
  if (!from_pool_) {
    heap_buffer_ = std::make_unique<uint8_t[]>(bytes);
    output_buffer_ = heap_buffer_.get();
  }
}

OutputLayer::~OutputLayer() {
  if (from_pool_) OutPoolRelease();
}

EdgeTpuExecutable::EdgeTpuExecutable(const platforms::darwinn::Executable* exe)
    : executable_(exe) {
  if (executable_->output_layers()) {
    for (const auto* output_layer : *(executable_->output_layers())) {
      output_layers_[output_layer->name()->c_str()] =
          new OutputLayer(output_layer);
    }
  }
}

EdgeTpuExecutable::~EdgeTpuExecutable() {
  for (auto entry : output_layers_) {
    delete entry.second;
  }
}

#define RETURN_IF_ERROR(expr) \
  do {                        \
    bool ret = expr;          \
    if (!ret) {               \
      return kTfLiteError;    \
    }                         \
  } while (0);

/* Diagnostic stage tag set on each USB-failure return.  Codes registered
 * in examples/sentai_runtime/error_codes.csv (0x0B60..0x0B63).  Cleared
 * to 0 on every Invoke entry so a stale tag from a prior failed invoke
 * never confuses a later report.
 *
 * Stage tag is checked + logged in CustomOpInvoke after the outer
 * Invoke returns kTfLiteError; placed there (in edgetpu_op.cc text) so
 * the format-string + printf code lives outside hot path entirely. */
extern "C" volatile uint16_t g_sentai_tpu_invoke_fail_code = 0;

/* Per-stage trace knob.  Off by default — when on, prints the dma_hints
 * order + each USB-in chunk outcome to dmesg.  Toggled from MicroPython
 * via sentai.diag.tpu_trace(0|1).  Trace helper lives in .sdram_text so
 * the diagnostic noise doesn't bloat ITCM. */
extern "C" volatile uint8_t g_sentai_tpu_trace = 0;
// sentai BISECTION TEST: default ON for this diagnostic build — redirect the
// output bulk-IN DMA to a safe scratch buffer (see OutputHint case). Set to 0
// to restore normal output writes.
extern "C" volatile uint8_t g_sentai_tpu_discard_output = 0;
// sentai: setter/getter so MicroPython (sentai.tpu.trace) can toggle the
// per-invoke hint + bulk-IN chunk trace at runtime for output-readback debug.
extern "C" void sentai_tpu_trace_set(int on) { g_sentai_tpu_trace = on ? 1 : 0; }
extern "C" int  sentai_tpu_trace_get(void)   { return (int)g_sentai_tpu_trace; }
__attribute__((noinline, cold, section(".sdram_text")))
static void trace_hint(char tag, const char* name, uint32_t bytes,
                       uint32_t offset) {
  printf("[tpu] %c name=%s bytes=%lu off=%lu\r\n", tag,
         name ? name : "(null)", (unsigned long)bytes, (unsigned long)offset);
}
__attribute__((noinline, cold, section(".sdram_text")))
static void trace_event(char tag, int32_t v1, int32_t v2) {
  printf("[tpu] %c v1=%ld v2=%ld\r\n", tag, (long)v1, (long)v2);
}
// W24-T9 (2026-10-31): a failed transfer inside Invoke leaves the Edge TPU
// mid-protocol (instructions delivered late by the orphan URB, inputs never
// sent, ...).  The device may still answer the SAME executable afterwards, but
// the next DIFFERENT executable wedges it hard (s257 model_switch_stress).
// Latch that state here; sentai_load_model() power-cycles the rail before it
// uploads a new model while the latch is set, and tpu.urb_sync_stats()
// reports both counters.
extern "C" volatile uint32_t g_sentai_tpu_desync_pending = 0;
extern "C" volatile uint32_t g_sentai_tpu_desync_count = 0;

#define RETURN_IF_ERROR_S(expr, CODE) \
  do {                                \
    if (!(expr)) {                    \
      g_sentai_tpu_invoke_fail_code = (CODE); \
      g_sentai_tpu_desync_pending = 1; \
      g_sentai_tpu_desync_count++;     \
      /* sentai: latch TPU error CSRs into RAM at the instant of fault, before \
       * the USB transport fully wedges (the fault kills the CDC REPL, so this \
       * snapshot is JTAG-readable from g_sentai_tpu_fault_csr afterward). */ \
      tpu_driver.LatchErrorCsrs((uint16_t)(CODE)); \
      return kTfLiteError;            \
    }                                 \
  } while (0);

// Reserve the host scratch buffer (activation spill) from the TFLM arena.
// Prepare-only API; Invoke resolves the index back to a pointer.  Wide
// models whose intermediate activations exceed on-chip SRAM carry a
// non-zero scratch_size_bytes(); everyone else gets idx = -1 and no arena
// cost.  RequestScratchBufferInArena auto-sizes the arena's scratch region,
// so an over-large request fails cleanly in AllocateTensors rather than
// corrupting memory at runtime.
TfLiteStatus EdgeTpuExecutable::PrepareScratch(TfLiteContext* context) {
  const uint32_t scratch_bytes = executable_->scratch_size_bytes();
  if (scratch_bytes == 0) {
    scratch_buffer_idx_ = -1;
    return kTfLiteOk;
  }
  return context->RequestScratchBufferInArena(context, scratch_bytes,
                                              &scratch_buffer_idx_);
}

/* Invoke is hot path but the SEMC fetch overhead (~few hundred ns once
 * the prefetch primes) is negligible against the 50-ms-class invoke
 * cycle.  Moving it to .sdram_text frees ~3 KB of m_text (ITCM) which
 * was at the 4-byte limit, blocking any diagnostic additions. */
__attribute__((section(".sdram_text")))
TfLiteStatus EdgeTpuExecutable::Invoke(const TpuDriver& tpu_driver,
                                       TfLiteContext* context,
                                       TfLiteNode* node) {
  if (s_loop_inflight) {                 // previous invoke failed while armed
    s_loop_inflight = 0;
    g_sentai_tpu_loop_n = 0;
    g_sentai_tpu_loop_stats[4]++;
    g_sentai_tpu_loop_stats[5] = 1;      // dirty: reload the model
    g_sentai_tpu_loop_stats[7] = (uint32_t)g_sentai_tpu_invoke_fail_code;
    s_loop_k = 0;
  }
  g_sentai_tpu_invoke_fail_code = 0;
  const TfLiteEvalTensor* input_tensor =
      tflite::micro::GetEvalInput(context, node, 0);
  const int input_size = tflite::micro::GetTensorShape(input_tensor).FlatSize();
  if (!input_tensor) {
    return kTfLiteError;
  }

  // Descriptor-cache hit detection.  A hit means: the caller is
  // invoking the SAME EdgeTpuExecutable instance it invoked last
  // time, and the executable's parameter_caching_token matches what
  // we already pushed to the TPU.  In that state the TPU's instruction
  // FIFO and its on-chip parameters are both still valid from the
  // previous invoke — we can skip BASE_ADDRESS_PARAMETER and
  // InstructionHint uploads entirely and just send the fresh input.
  const uint64_t this_token = executable_->parameter_caching_token();
  const bool cache_hit = (g_sentai_tpu_desc_cache_enabled != 0) &&
                         (g_sentai_tpu_desc_cache_exe == this) &&
                         (g_sentai_tpu_desc_cache_token == this_token) &&
                         (this_token != 0ULL);

  bool loop_on = false;
  if (g_sentai_tpu_loop_n > 0 && !g_sentai_tpu_loop_stats[5] &&
      executable_->instruction_bitstreams() &&
      executable_->instruction_bitstreams()->size() == 1 &&
      executable_->instruction_bitstreams()->Get(0)->bitstream()->size() + 64 ==
          s_loop_size) {
    loop_on = true;
    s_loop_inflight = 1;
  }
  const bool loop_first = loop_on && (s_loop_k == 0);
  const bool loop_last  = loop_on && (s_loop_k == g_sentai_tpu_loop_n - 1);

  const platforms::darwinn::DmaDescriptorHint* dma_hint;
  const char* name;
  uint8_t* output;
  int32_t ins_idx;
  const flatbuffers::Vector<uint8_t>* bitstream;

  // EXP-s274 crash guard (build 1777): two MemManage faults (loop on, throttle
  // off, HTTP traffic) dereferenced a NULL dma_hints().  Record who/what and
  // fail the invoke instead of faulting.  Read via sys.peek32(&g_sentai_tpu_nohint_diag).
  if (!executable_->dma_hints() || !executable_->dma_hints()->hints()) {
    g_sentai_tpu_nohint_diag[0]++;
    g_sentai_tpu_nohint_diag[1] = (uint32_t)(uintptr_t)this;
    g_sentai_tpu_nohint_diag[2] = (uint32_t)(uintptr_t)executable_;
    g_sentai_tpu_nohint_diag[3] = (uint32_t)executable_->type();
    g_sentai_tpu_nohint_diag[4] = (uint32_t)(executable_->instruction_bitstreams() ?
                                             executable_->instruction_bitstreams()->size() : 0xFFFFu);
    g_sentai_tpu_nohint_diag[5] = (uint32_t)loop_on | ((uint32_t)s_loop_k << 8);
    g_sentai_tpu_nohint_diag[6] = g_sentai_tpu_loop_stats[1];
    g_sentai_tpu_nohint_diag[7] = (uint32_t)(uintptr_t)g_sentai_tpu_desc_cache_exe;
    const char* tn = pcTaskGetName(nullptr);
    for (int i = 0; i < 16 && tn && tn[i]; ++i)
      ((volatile char*)&g_sentai_tpu_nohint_diag[8])[i] = tn[i];
    const uint32_t* raw = reinterpret_cast<const uint32_t*>(executable_);
    g_sentai_tpu_nohint_diag[12] = raw[0];
    g_sentai_tpu_nohint_diag[13] = raw[1];
    s_loop_inflight = 0;
    return kTfLiteError;
  }
  for (const auto* hint : *(executable_->dma_hints()->hints())) {
    switch (hint->any_hint_type()) {
      case platforms::darwinn::AnyHint_DmaDescriptorHint: {
        dma_hint = hint->any_hint_as_DmaDescriptorHint();
        switch (dma_hint->meta()->desc()) {
          case platforms::darwinn::Description_BASE_ADDRESS_PARAMETER: {
            if (cache_hit) {
              g_sentai_tpu_desc_cache_skip_params++;
              break;
            }
            g_sentai_tpu_desc_cache_sent_params++;
            if (g_sentai_tpu_trace)
              trace_hint('P',
                         dma_hint->meta()->name() ? dma_hint->meta()->name()->c_str() : nullptr,
                         dma_hint->size_in_bytes(), dma_hint->offset_in_bytes());
            uint32_t t0 = tpu_cyc();
            RETURN_IF_ERROR_S(tpu_driver.SendParameters(
                executable_->parameters()->data() + dma_hint->offset_in_bytes(),
                dma_hint->size_in_bytes()), 0x0B60);
            g_sentai_tpu_cyc_params += (tpu_cyc() - t0);
            g_sentai_tpu_n_params   += 1;
            g_sentai_tpu_by_params  += dma_hint->size_in_bytes();
            break;
          }
          case platforms::darwinn::Description_BASE_ADDRESS_INPUT_ACTIVATION: {
            name = dma_hint->meta()->name()->c_str();
            // s240/YUV420 MULTI-INPUT: route each input layer to the model
            // input tensor whose element count matches.  Single-input RGB
            // models keep using input 0 (the default below).  Sizes are
            // distinct per input (e.g. dual-input YUV420: UV 153600 vs Y
            // 307200), so element-count matching is unambiguous.
            const TfLiteEvalTensor* in_t = input_tensor;  // default: input 0
            int in_sz = input_size;
            int in_k = 0;                                  // node input index of in_t
            if (executable_->input_layers()) {
              for (const auto* input_layer : *(executable_->input_layers())) {
                if (!strcmp(input_layer->name()->c_str(), name)) {
                  const int want = (int)input_layer->x_dim() *
                                   (int)input_layer->y_dim() *
                                   (int)input_layer->z_dim();
                  if (node->inputs->size > 1) {
                    for (int k = 0; k < node->inputs->size; k++) {
                      const TfLiteEvalTensor* t =
                          tflite::micro::GetEvalInput(context, node, k);
                      if (t && tflite::micro::GetTensorShape(t).FlatSize() == want) {
                        in_t = t; in_sz = want; in_k = k; break;
                      }
                    }
                  }
                  break;
                }
              }
            }
            // sentai 2026-11-01 (EXP-s262 finding): the "zero-copy pointer
            // patch" in sentai_tpu_invoke_with_input(s2) rewrites the
            // TfLiteTensor returned by MicroInterpreter::input_tensor(), but
            // TFLM copies the data pointer into that struct at allocation
            // time -- the EvalTensor read HERE keeps the arena address, so
            // the TPU was fed the untouched arena (output identical for any
            // scene; verified on the board).  The invoke wrappers now publish
            // the caller's buffer per node-input index and this is the one
            // place that consumes it.  nullptr = plain eval-tensor data.
            uint8_t* in_data = in_t->data.uint8;
            if (in_k >= 0 && in_k < (int)(sizeof(g_sentai_tpu_input_override) /
                                        sizeof(g_sentai_tpu_input_override[0])) &&
                g_sentai_tpu_input_override[in_k]) {
              in_data = g_sentai_tpu_input_override[in_k];
            }
            if (executable_->input_layers()) {
              for (const auto* input_layer : *(executable_->input_layers())) {
                if (!strcmp(input_layer->name()->c_str(), name)) {
                  if (OutputLayer::SignedDataType(input_layer->data_type())) {
                    OutputLayer::TransformSignedDataType(
                        in_data, in_sz,
                        TensorDataTypeSize(input_layer->data_type()),
                        input_layer->x_dim(), input_layer->y_dim(),
                        input_layer->z_dim());
                  }
                  break;
                }
              }
            }
            {
              if (g_sentai_tpu_trace) trace_hint('I', name,
                  dma_hint->size_in_bytes(), dma_hint->offset_in_bytes());
              uint32_t t0 = tpu_cyc();
              RETURN_IF_ERROR_S(tpu_driver.SendInputs(
                  in_data + dma_hint->offset_in_bytes(),
                  dma_hint->size_in_bytes()), 0x0B61);
              g_sentai_tpu_cyc_input += (tpu_cyc() - t0);
              g_sentai_tpu_n_input   += 1;
              g_sentai_tpu_by_input  += dma_hint->size_in_bytes();
            }
            break;
          }
          case platforms::darwinn::Description_BASE_ADDRESS_OUTPUT_ACTIVATION: {
            name = dma_hint->meta()->name()->c_str();
            if (output_layers_.find(name) == output_layers_.end()) {
              printf("Executable does not have output layer %s\r\n", name);
              break;
            }
            output = output_layers_.at(name)->output_buffer();
            // sentai BISECTION TEST (g_sentai_tpu_discard_output): redirect the
            // output bulk-IN DMA to a large safe scratch buffer instead of the
            // real (heap) output buffer. If this makes c2f_thick stop crashing
            // the board, the crash IS the output memory write (overflow /
            // corruption). If it still crashes, the output write is NOT the
            // cause. Big enough for any single output DMA on these models.
            {
              static uint8_t s_output_discard[256 * 1024]
                  __attribute__((aligned(32), section(".sdram_bss")));
              if (g_sentai_tpu_discard_output &&
                  dma_hint->size_in_bytes() <= sizeof(s_output_discard)) {
                output = s_output_discard;
              }
            }
            if (g_sentai_tpu_trace) {
              OutputLayer* ol = output_layers_.at(name);
              // sentai diag: DMA write size vs allocated buffer size. If
              // dma > alloc, GetOutputs overflows the heap buffer.
              printf("[obuf] %s dma=%lu alloc=%lu raw=%lu exec=%d %s\r\n", name,
                     (unsigned long)dma_hint->size_in_bytes(),
                     (unsigned long)ol->alloc_size(),
                     (unsigned long)ol->raw_size_bytes(), ol->exec_count(),
                     dma_hint->size_in_bytes() > ol->alloc_size()
                         ? "*** OVERFLOW ***" : "ok");
              trace_hint('O', name, dma_hint->size_in_bytes(),
                         dma_hint->offset_in_bytes());
            }
            // s240 BOUNDS GUARD: the output bulk-IN DMA must not write past the
            // heap output_buffer_ (sized alloc_size()).  An overrun corrupts the
            // heap -> delayed crash.  Skip the guard only on the discard path
            // (256 KB scratch, checked above).  Clean error instead of corruption.
            {
              OutputLayer* olg = output_layers_.at(name);
              const bool discarding = (output != olg->output_buffer());
              if (!discarding &&
                  static_cast<uint32_t>(dma_hint->size_in_bytes()) > olg->alloc_size()) {
                g_sentai_tpu_invoke_fail_code = 0x0B63;
                if (g_sentai_tpu_trace)
                  printf("[obuf] *** OVERFLOW BLOCKED *** %s dma=%lu alloc=%lu\r\n",
                         name, (unsigned long)dma_hint->size_in_bytes(),
                         (unsigned long)olg->alloc_size());
                return kTfLiteError;
              }
            }
            uint32_t t0 = tpu_cyc();
            RETURN_IF_ERROR_S(
                tpu_driver.GetOutputs(output, dma_hint->size_in_bytes()),
                0x0B63);
            g_sentai_tpu_cyc_output += (tpu_cyc() - t0);
            g_sentai_tpu_n_output   += 1;
            g_sentai_tpu_by_output  += dma_hint->size_in_bytes();
            break;
          }
          case platforms::darwinn::Description_BASE_ADDRESS_SCRATCH: {
            // Wide-model activation spill (e.g. c2f_thick): intermediate
            // activations don't fit on-chip, so the compiler splits compute
            // into two halves joined by a host round-trip -- OUTFEED drains
            // the spill to M7 RAM, a FENCE orders it, INFEED feeds it back.
            // The original coralmicro port had no case here (default: break),
            // so the TPU's spill DMA had no host peer: the bulk-IN/-OUT
            // streams desynced (the pending output read returned spill bytes)
            // and the USB endpoint wedged -> watchdog reset.  Service the
            // round-trip using the arena scratch buffer reserved in Prepare.
            if (scratch_buffer_idx_ < 0) {
              g_sentai_tpu_invoke_fail_code = 0x0B65;
              return kTfLiteError;
            }
            uint8_t* scratch = static_cast<uint8_t*>(
                context->GetScratchBuffer(context, scratch_buffer_idx_));
            if (scratch == nullptr) {
              g_sentai_tpu_invoke_fail_code = 0x0B65;
              return kTfLiteError;
            }
            // s240 BOUNDS GUARD: never let the spill DMA read/write past the
            // reserved arena scratch region.  Without this, an OUTFEED whose
            // offset+size exceeds scratch_size_bytes() overwrites adjacent
            // tensors in the arena -> silent corruption -> "works fine then
            // crashes" (the c2f_thick wedge class).  Turn the overrun into a
            // clean, diagnosable error (0x0B65) instead of memory corruption.
            {
              const uint64_t need =
                  (uint64_t)dma_hint->offset_in_bytes() +
                  (uint64_t)dma_hint->size_in_bytes();
              const uint64_t cap = executable_->scratch_size_bytes();
              if (need > cap) {
                g_sentai_tpu_invoke_fail_code = 0x0B65;
                if (g_sentai_tpu_trace)
                  printf("[scratch] *** OVERRUN *** off=%lu sz=%lu need=%lu cap=%lu\r\n",
                         (unsigned long)dma_hint->offset_in_bytes(),
                         (unsigned long)dma_hint->size_in_bytes(),
                         (unsigned long)need, (unsigned long)cap);
                return kTfLiteError;
              }
            }
            uint8_t* p = scratch + dma_hint->offset_in_bytes();
            if (hint->direction() == platforms::darwinn::Direction_OUTFEED) {
              if (g_sentai_tpu_trace)
                trace_hint('S', nullptr, dma_hint->size_in_bytes(),
                           dma_hint->offset_in_bytes());
              RETURN_IF_ERROR_S(
                  tpu_driver.GetScratch(p, dma_hint->size_in_bytes()), 0x0B65);
            } else {
              if (g_sentai_tpu_trace)
                trace_hint('s', nullptr, dma_hint->size_in_bytes(),
                           dma_hint->offset_in_bytes());
              RETURN_IF_ERROR_S(
                  tpu_driver.SendScratch(p, dma_hint->size_in_bytes()), 0x0B66);
            }
            break;
          }
          default:
            break;
        }
        break;
      }
      case platforms::darwinn::AnyHint_InstructionHint: {
        if (loop_on) {
          if (!loop_first) {
            g_sentai_tpu_loop_stats[2] += s_loop_size / 1024;
            break;                       // program already running on the TPU
          }
          g_sentai_tpu_loop_stats[0]++;
          uint32_t t0 = tpu_cyc();
          RETURN_IF_ERROR_S(
              tpu_driver.SendInstructions(s_loop_prog, s_loop_size), 0x0B62);
          g_sentai_tpu_cyc_ins += (tpu_cyc() - t0);
          g_sentai_tpu_n_ins   += 1;
          g_sentai_tpu_by_ins  += s_loop_size;
          break;
        }
        if (cache_hit) {
          g_sentai_tpu_desc_cache_skip_ins++;
          break;
        }
        g_sentai_tpu_desc_cache_sent_ins++;
        ins_idx =
            hint->any_hint_as_InstructionHint()->instruction_chunk_index();
        bitstream =
            executable_->instruction_bitstreams()->Get(ins_idx)->bitstream();
        if (g_sentai_tpu_trace)
          trace_event('N', ins_idx, (int32_t)bitstream->size());
        uint32_t t0 = tpu_cyc();
        RETURN_IF_ERROR_S(
            tpu_driver.SendInstructions(bitstream->data(), bitstream->size()),
            0x0B62);
        g_sentai_tpu_cyc_ins += (tpu_cyc() - t0);
        g_sentai_tpu_n_ins   += 1;
        g_sentai_tpu_by_ins  += bitstream->size();
        break;
      }
      default:
        break;
    }
  }

  if (loop_on && !loop_last) {
    g_sentai_tpu_loop_stats[3]++;      // sc_int_0 comes once, after frame N-1
  } else {
    uint32_t t0 = tpu_cyc();
    RETURN_IF_ERROR_S(tpu_driver.ReadEvent(), 0x0B64);
    g_sentai_tpu_cyc_event += (tpu_cyc() - t0);
    g_sentai_tpu_n_event   += 1;
  }
  if (loop_on) {                        // all USB legs of this frame done
    g_sentai_tpu_loop_stats[1]++;
    s_loop_k = loop_last ? 0 : s_loop_k + 1;
    s_loop_inflight = 0;
  }

  // Refresh cache key AFTER a successful full upload.  On a cache-hit
  // we skipped params + instructions, so the stored key was never
  // invalidated and still matches.  On a cache-miss (first invoke, or
  // different exe, or token mismatch) we just pushed fresh state to
  // the TPU — remember that state for the next invoke.
  if (!cache_hit && g_sentai_tpu_desc_cache_enabled != 0 && this_token != 0ULL) {
      g_sentai_tpu_desc_cache_exe   = this;
      g_sentai_tpu_desc_cache_token = this_token;
  }

  if (!output_layers_.empty()) {
    for (int i = 0; i < node->outputs->size; ++i) {
      const TfLiteEvalTensor* output_tensor =
          tflite::micro::GetEvalOutput(context, node, i);
      const int output_size =
          tflite::micro::GetTensorShape(output_tensor).FlatSize();
      if (!output_tensor) {
        return kTfLiteError;
      }
      name = executable_->output_layers()->Get(i)->name()->c_str();
      if (output_layers_.find(name) == output_layers_.end()) {
        printf("Executable does not have buffer for %s\r\n", name);
        return kTfLiteError;
      }
      OutputLayer* output_layer = output_layers_[name];

      output_layer->Relayout(output_tensor->data.uint8);
      output_layer->TransformSignedDataType(output_tensor->data.uint8,
                                            output_size);
    }
  }

  return kTfLiteOk;
}

int OutputLayer::DataTypeSize() const {
  return TensorDataTypeSize(output_layer_->data_type());
}

bool OutputLayer::SignedDataType() const {
  return SignedDataType(output_layer_->data_type());
}

bool OutputLayer::SignedDataType(platforms::darwinn::DataType type) {
  switch (type) {
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT8:
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT16:
      return true;

    case platforms::darwinn::DataType_FIXED_POINT8:
    case platforms::darwinn::DataType_FIXED_POINT16:
      // TODO(b/136014872): DataType_SIGNED_FIXED_POINT32 (previously
      // DataType_FIXED_POINT32) is a signed number, see b/135944737.
      // However, the function returns false, which looks like a bug.
      // Please confirm it.
    case platforms::darwinn::DataType_SIGNED_FIXED_POINT32:
    case platforms::darwinn::DataType_BFLOAT:
    case platforms::darwinn::DataType_HALF:
    case platforms::darwinn::DataType_SINGLE:
      return false;
  }

  return false;
}

void OutputLayer::Relayout(uint8_t* dest) const {
  uint8_t* src = output_buffer_;
  const auto data_type_size = DataTypeSize();
  const int z_bytes = z_dim() * data_type_size;

  if (y_dim() == 1 && x_dim() == 1) {
    // One dimensional output (only z-dimension).
    if (src != dest) {
      const int padded_size_bytes = PaddedSizeBytes();
      const int actual_size_bytes = ActualSizeBytes();
      const int executions = execution_count_per_inference();
      if (executions == 1 || padded_size_bytes == actual_size_bytes) {
        memcpy(dest, src, z_bytes * executions);
      } else {
        // Remove padding values at the end of each execution.
        const int padded_size_per_execution =
            (padded_size_bytes - actual_size_bytes) / executions;
        for (int i = 0; i < executions; ++i) {
          memcpy(dest, src, z_bytes);
          dest += z_bytes;
          src += z_bytes + padded_size_per_execution;
        }
      }
    }
  } else {
    int z_bytes_padded;
    if (x_dim() > 1) {
      // If x-dim is > 1, padded-z-size can be deduced by looking at
      // difference between offset of element y=0,x=0,z=0 and y=0,x=1,z=0.
      z_bytes_padded = GetBufferIndex(0, 1, 0) - GetBufferIndex(0, 0, 0);
    } else {
      // Otherwise when x-dim is 1 (y-dim must be > 1 in that case),
      // padded-z-size can be deduced by looking at difference between
      // offset of element y=0,x=0,z=0 and y=1,x=0,z=0.
      z_bytes_padded = GetBufferIndex(1, 0, 0) - GetBufferIndex(0, 0, 0);
    }
    z_bytes_padded *= data_type_size;

    const auto* layout = output_layer_->any_layer_as_OutputLayer()->layout();
    int last_x = 0;
    size_t active_tile_x_count = 0;

    int last_x_tile = layout->x_coordinate_to_linear_tile_id_map()->Get(0);

    for (int x = 1; x < x_dim(); ++x) {
      int cur_x_tile = layout->x_coordinate_to_linear_tile_id_map()->Get(x);
      if (cur_x_tile != last_x_tile) {
        active_tile_x_sizes_[active_tile_x_count] = x - last_x;
        active_tile_x_count++;
        last_x_tile = cur_x_tile;
        last_x = x;
      }
    }
    active_tile_x_sizes_[active_tile_x_count] = x_dim() - last_x;
    active_tile_x_count++;

    // When the num_z_bytes parameter is a compile-time constant, the
    // conditions in the innermost loop will be replaced with a single
    // optimized path, specialized for that value. Specialization is
    // provided for num_z_bytes value of 1 and 3. We can also make this a
    // helper function and still realize the benefits provided we have a
    // guaranteed way of ensuring this function would be inlined so that the
    // compiler optimizations based on compile-time-constants can kick in.
#define RELAYOUT_WITH_Z_BYTES_SPECIALIZATION(num_z_bytes, num_z_bytes_padded) \
  do {                                                                        \
    for (int y = 0; y < y_dim(); ++y) {                                       \
      const auto y_buffer_index = GetYBufferIndex(y);                         \
      int tile_starting_x = 0;                                                \
      for (size_t x_tile = 0; x_tile < active_tile_x_count; ++x_tile) {       \
        const unsigned char* source =                                         \
            src + GetBufferIndex(y_buffer_index, tile_starting_x, 0) *        \
                      data_type_size;                                         \
        const int tile_x_size = active_tile_x_sizes_[x_tile];                 \
        for (int local_offset_x = 0; local_offset_x < tile_x_size;            \
             ++local_offset_x) {                                              \
          if ((num_z_bytes) == 1) {                                           \
            *dest = *source;                                                  \
          } else if ((num_z_bytes) == 3) {                                    \
            *(dest + 0) = *(source + 0);                                      \
            *(dest + 1) = *(source + 1);                                      \
            *(dest + 2) = *(source + 2);                                      \
          } else {                                                            \
            memcpy(dest, source, (num_z_bytes));                              \
          }                                                                   \
          dest += (num_z_bytes);                                              \
          source += (num_z_bytes_padded);                                     \
        }                                                                     \
        tile_starting_x += tile_x_size;                                       \
      }                                                                       \
    }                                                                         \
  } while (0)

    if (z_bytes == 1) {
      // Specialization for z_bytes = 1 (grayscale image).
      RELAYOUT_WITH_Z_BYTES_SPECIALIZATION(1, 4);
    } else if (z_bytes == 3) {
      // Specialization for z_bytes = 3 (RGB image).
      RELAYOUT_WITH_Z_BYTES_SPECIALIZATION(3, 4);
    } else {
      // Default.
      RELAYOUT_WITH_Z_BYTES_SPECIALIZATION(z_bytes, z_bytes_padded);
    }

#undef RELAYOUT_WITH_Z_BYTES_SPECIALIZATION
  }
}

void OutputLayer::TransformSignedDataType(uint8_t* buffer, int buffer_size,
                                          int data_type_size, int x_dim,
                                          int y_dim, int z_dim) {
  int buffer_index = 0;

  for (int y = 0; y < y_dim; ++y) {
    for (int x = 0; x < x_dim; ++x) {
      for (int z = 0; z < z_dim; ++z) {
        // XORing with 128 on the last byte of each entry will flip the
        // MSB of each entry. Please note that bytes are stored little
        // endian.
        int msb_index = buffer_index + data_type_size - 1;
        buffer[msb_index] = buffer[msb_index] ^ 128;
        buffer_index += data_type_size;
      }
    }
  }
}

void OutputLayer::TransformSignedDataType(uint8_t* buffer,
                                          int buffer_size) const {
  if (!SignedDataType()) {
    return;
  }

  if (buffer_size < ActualSizeBytes()) {
    printf("Provided buffer size is less than actual size_bytes.");
    return;
  }

  TransformSignedDataType(buffer, buffer_size, DataTypeSize(), x_dim(), y_dim(),
                          z_dim());
}

// Used in GetBufferIndex(int y, int x, int z)
OutputLayer::YBufferIndex OutputLayer::GetYBufferIndex(int y) const {
  const auto& layout = output_layer_->any_layer_as_OutputLayer()->layout();
  YBufferIndex output;
  output.y_linearized_tile_id =
      layout->y_coordinate_to_linear_tile_id_map()->Get(y);
  output.local_y_coordinate = layout->y_coordinate_to_local_y_offset()->Get(y);
  return output;
}

int OutputLayer::GetBufferIndex(int y, int x, int z) const {
  return GetBufferIndex(GetYBufferIndex(y), x, z);
}

int OutputLayer::GetBufferIndex(const YBufferIndex& y_buffer_index, int x,
                                int z) const {
  const auto& layout = output_layer_->any_layer_as_OutputLayer()->layout();
  const int linear_tile_id =
      y_buffer_index.y_linearized_tile_id +
      layout->x_coordinate_to_linear_tile_id_map()->Get(x);
  const int global_tile_byte_offset =
      layout->linearized_tile_byte_offset()->Get(linear_tile_id);

  const int local_x_byte_offset =
      layout->x_coordinate_to_local_byte_offset()->Get(x);
  const int local_y_byte_offset =
      y_buffer_index.local_y_coordinate *
      layout->x_coordinate_to_local_y_row_size()->Get(x);

  return global_tile_byte_offset + local_y_byte_offset + local_x_byte_offset +
         z;
}

}  // namespace coralmicro
