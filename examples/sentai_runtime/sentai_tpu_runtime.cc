// EdgeTPU runtime state, multi-slot invoke wrappers, input quantization,
// tensor introspection, and YOLO decode / NMS post-processing.
// Extracted from sentai_runtime.cc (WBS-s289).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "libs/tpu/edgetpu_manager.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_interpreter.h"

#include "sentai_runtime_internal.h"

namespace coralmicro {

// External-linkage state — accessed by sentai_slow_bridge.cc (OCRAM)
// Aligned to 32 bytes so the TFLite input tensor (which inherits the arena's
// base alignment) lands on an eDMA 32-byte burst boundary.  TFLite Micro's
// per-tensor allocator then rounds tensor offsets to its own 16-byte stride,
// but as long as the arena itself is 32-aligned the odds of hitting a 32-byte
// boundary for the input tensor are high for typical sizes.  See
// detection_task.cc:sentai_dma_memcpy — 32-byte width path yields ~300 MB/s
// vs 50 MB/s for the 8-byte fallback on SEMC SDRAM.
// 2026-04-24: 1 MB → 2 MB.  yolo26 768×512 reports 1162 KB used —
// the previous 1 MB array overflowed by 138 KB into adjacent
// .sdram_bss (micropython/http/audio/BLE BSS) because
// sentai_slow_bridge.cc was still passing 8 MB as the arena size
// to MicroInterpreter.  2 MB matches the updated kTensorArenaSize
// in the slow bridge and gives ~1.8× headroom for this model.
// Arena stays in SDRAM; OCRAM relocation is a separate follow-up.
// EXP-s283: raw TPU output buffers in OCRAM (libs/tpu/edgetpu_executable.cc
// takes them from here; the first model loaded gets them, later slots fall
// back to the heap).  OCRAM has 78 KB free next to .tpu_input.
static uint8_t s_tpu_output_pool[60 * 1024]
    __attribute__((aligned(32), section(".ocram_bss")));
extern "C" uint8_t* coralmicro_tpu_output_pool(uint32_t* size_out) {
  if (size_out != nullptr) *size_out = sizeof(s_tpu_output_pool);
  return s_tpu_output_pool;
}

uint8_t tensor_arena[2 * 1024 * 1024]
    __attribute__((aligned(32)))
    __attribute__((section(".sdram_noinit")));   // EXP-s279: not zeroed at boot (TFLM initialises what it allocates)

// Multi-slot extension (Phase 1 retry, 2026-04-28).  Slots 1 and 2
// arenas are HEAP-allocated, NOT placed in .sdram_bss — adding more
// static buffers there shifts the FileX/LevelX state and silently
// breaks NAND I/O (see project_filex_layout_fragility.md).  malloc
// from m_heap (16 MB free) is fine; we lazily allocate on first
// load_slot(N>0) call so unused slots cost zero memory.
constexpr int kNumTpuSlots = 3;
constexpr int kSlotArenaSize = 2 * 1024 * 1024;
uint8_t* g_slot_arena[kNumTpuSlots] = {
    tensor_arena, nullptr, nullptr,   // slot 0 fixed; slots 1/2 lazy-alloc
};
tflite::MicroInterpreter* g_slot_interp[kNumTpuSlots] = {
    nullptr, nullptr, nullptr,
};
std::vector<uint8_t>* g_slot_model_data[kNumTpuSlots] = {
    nullptr, nullptr, nullptr,
};
volatile bool g_slot_ready[kNumTpuSlots] = { false, false, false };

// Phase 2b note (2026-04-28): per-slot output-type dispatch (NMS /
// CLASSIFY / 2HEAD post-processing) was scoped out for now.  Output
// stays RAW per slot — REPL reads bytes via `sentai.tpu.output_slot(N, idx)`,
// host-side does whatever post-processing it wants.  When a real
// consumer needs typed output, revisit per the design sketch in
// experiment.md "Phase 2b output type design".

// Slot 0 keeps its legacy variable names — they're aliases for the
// slot-array entries.  Other TUs (sentai_slow_bridge.cc) use the
// legacy names; we keep them as separate-but-mirrored storage to
// avoid the cross-TU C++ reference linkage corner cases that bit us
// in the first attempt.
tflite::MicroInterpreter* g_interpreter = nullptr;
volatile bool g_tpu_ready = false;
std::vector<uint8_t>* g_model_data = nullptr;
std::shared_ptr<EdgeTpuContext> g_tpu_context;
// Runtime-selectable Edge TPU clock (kLow 63 / kMedium 125 / kHigh 250 / kMax 500 MHz).
// Set via sentai.tpu.set_mode(n); read by Main()'s OpenDevice and by the
// re-open retry in sentai_load_model.  Default kMax (was hardcoded pre-#1590).
PerformanceMode g_tpu_mode = PerformanceMode::kMax;

// Slot 0 ↔ legacy global sync is done INLINE in
// sentai_load_model_slot() (sentai_slow_bridge.cc) — both stores
// happen back-to-back when slot==0.  Earlier `sync_slot0_to_legacy` /
// `sync_legacy_to_slot0` helpers were removed (build #1102) as
// unused dead code.

}  // namespace coralmicro

extern "C" int sentai_tpu_get_mode(void) {
  switch (coralmicro::g_tpu_mode) {
    case coralmicro::PerformanceMode::kLow:    return 0;
    case coralmicro::PerformanceMode::kMedium: return 1;
    case coralmicro::PerformanceMode::kHigh:   return 2;
    case coralmicro::PerformanceMode::kMax:
    default:                                   return 3;
  }
}

// ===================== C bridge for MicroPython =====================
// Called from modsentai.c (C code) - need extern "C" linkage

// sentai_load_model, sentai_load_image → moved to sentai_slow_bridge.cc (OCRAM)

// Internal invoke — no pipeline guard.  Called by detection_task.cc.
// s240: the TPU invoke's USB transfers starve SysTick (the tick ISR is
// preempted by the high-priority USB host task), so xTaskGetTickCount()
// UNDER-COUNTS during Invoke() — it reported ~6 ms for a real 35 ms invoke,
// making every invoke benchmark bogus (167 "fps", physically impossible over
// USB2).  Use the GPT1-backed run-time counter (vPortGetRunTimeCounterValue,
// microseconds, hardware timer, not ISR-dependent — same source as
// sentai.rtos.micros()) and return real milliseconds.
extern "C" uint32_t vPortGetRunTimeCounterValue(void);
extern "C" uint8_t* volatile g_sentai_tpu_input_override[4];
extern "C" int sentai_tpu_invoke_internal(void) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  // EXP-s269 (2026-11-02): the plain invoke (tpu.load_image / set_input + tpu.invoke)
  // never fed the TPU either -- EdgeTpuExecutable reads the EvalTensor's data
  // pointer, which is not the persistent TfLiteTensor data that load_image fills
  // (same mechanism as the W24-T16 direct-path fix; fingerprint identical for a
  // black, a white and a natural image).  Publish every input tensor's persistent
  // data pointer through g_sentai_tpu_input_override for the duration of the call
  // unless a caller already set one.
  auto* interp = coralmicro::g_interpreter;
  const int n_in = (int)interp->inputs().size();
  uint8_t* prev[4] = {nullptr, nullptr, nullptr, nullptr};
  bool set[4] = {false, false, false, false};
  for (int k = 0; k < n_in && k < 4; ++k) {
    prev[k] = g_sentai_tpu_input_override[k];
    if (!prev[k]) {
      auto* t = interp->input_tensor(k);
      if (t && t->data.uint8) { g_sentai_tpu_input_override[k] = t->data.uint8; set[k] = true; }
    }
  }
  uint32_t t0 = vPortGetRunTimeCounterValue();
  TfLiteStatus rc = interp->Invoke();
  uint32_t t1 = vPortGetRunTimeCounterValue();
  for (int k = 0; k < 4; ++k) if (set[k]) g_sentai_tpu_input_override[k] = prev[k];
  if (rc != kTfLiteOk) return -2;
  return (int)((t1 - t0) / 1000u);   // µs -> ms (real)
}

// Direct-input invoke: swap the TFLite input tensor's data pointer to
// `input_buf` for the duration of this Invoke, then restore the original
// arena-backed pointer before returning.  This lets PrepTask write the
// per-frame bytes directly into its own 32-byte aligned ping-pong buffer
// and have InferTask point TFLite at that buffer — eliminating the
// staging→tensor memcpy entirely.
//
// Safety (embeded.md §C/§F):
//   - Both saves and the Invoke happen on the InferTask thread; no
//     concurrent mutator touches input->data.uint8 while we own it.
//   - The restore runs on EVERY exit path (success, Invoke failure, bad
//     input tensor) so a subsequent legacy-path call or external caller
//     of `sentai_get_tensor_info` observes the arena pointer.
//   - `input_buf` is trusted — the caller owns the buffer's lifetime
//     and must keep it valid until this function returns.
// 2026-11-01 (EXP-s262 finding): patching input_tensor(k)->data alone does
// NOT reach the Edge TPU op -- TFLM copies the pointer into that TfLiteTensor
// at allocation and the op reads the EvalTensor (verified on the board: the
// output was scene-independent and equal to an invoke on the untouched arena).
// The executable now honours g_sentai_tpu_input_override[k]; the wrappers
// publish the caller's buffers there for the duration of Invoke().
extern "C" int sentai_tpu_invoke_with_input(uint8_t* input_buf) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  if (input_buf == nullptr) return -3;
  auto* input = coralmicro::g_interpreter->input_tensor(0);
  if (!input) return -4;
  uint8_t* const saved = input->data.uint8;
  input->data.uint8 = input_buf;
  g_sentai_tpu_input_override[0] = input_buf;
  uint32_t t0 = vPortGetRunTimeCounterValue();   // µs (SysTick starves during invoke)
  TfLiteStatus rc = coralmicro::g_interpreter->Invoke();
  uint32_t t1 = vPortGetRunTimeCounterValue();
  g_sentai_tpu_input_override[0] = nullptr;
  input->data.uint8 = saved;   // restore on ALL paths (no early return between)
  if (rc != kTfLiteOk) return -2;
  return (int)((t1 - t0) / 1000u);   // µs -> ms (real)
}

// Public invoke — blocks while detection pipeline owns the TPU.
extern "C" int sentai_tpu_invoke(void) {
  if (sentai_detection_is_running()) return -10;  // pipeline owns TPU
  return sentai_tpu_invoke_internal();
}

// ---- Multi-slot invoke / accessors (Phase 1 retry, 2026-04-28) ----

extern "C" int sentai_tpu_slot_count(void) { return coralmicro::kNumTpuSlots; }

extern "C" int sentai_tpu_slot_ready(int slot) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  return (coralmicro::g_slot_ready[slot]
          && coralmicro::g_slot_interp[slot]) ? 1 : 0;
}

extern "C" int sentai_tpu_invoke_slot(int slot) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return -3;
  if (slot == 0 && sentai_detection_is_running()) return -10;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return -1;
  auto* interp = coralmicro::g_slot_interp[slot];
  uint32_t t0 = vPortGetRunTimeCounterValue();   // µs (SysTick starves during invoke)
  if (interp->Invoke() != kTfLiteOk) return -2;
  uint32_t t1 = vPortGetRunTimeCounterValue();
  return (int)((t1 - t0) / 1000u);   // µs -> ms (real)
}

// Same pointer-patch trick as sentai_tpu_invoke_with_input for slot N.
// Caller passes a buffer (typically OCRAM .tpu_input shared across
// slots for the future per-cam pipeline dispatcher).
extern "C" int sentai_tpu_invoke_slot_with_input(int slot, uint8_t* buf) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return -3;
  if (slot == 0 && sentai_detection_is_running()) return -10;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return -1;
  if (buf == nullptr) return -3;
  auto* interp = coralmicro::g_slot_interp[slot];
  auto* input = interp->input_tensor(0);
  if (!input) return -4;
  uint8_t* const saved = input->data.uint8;
  input->data.uint8 = buf;
  g_sentai_tpu_input_override[0] = buf;
  uint32_t t0 = vPortGetRunTimeCounterValue();   // µs (SysTick starves during invoke)
  TfLiteStatus rc = interp->Invoke();
  uint32_t t1 = vPortGetRunTimeCounterValue();
  g_sentai_tpu_input_override[0] = nullptr;
  input->data.uint8 = saved;
  if (rc != kTfLiteOk) return -2;
  return (int)((t1 - t0) / 1000u);   // µs -> ms (real)
}

// s240/YUV420: dual-input direct invoke.  Binds input[0]=UV, input[1]=Y (the
// c2f_thick_yuv420 model order — verified via the tflite: input[0]
// serving_default_uv [1,240,320,2], input[1] serving_default_y [1,480,640,1]),
// invokes, and restores both data pointers.  Same zero-copy pointer-patch as
// sentai_tpu_invoke_with_input, extended to two planes.  Returns real ms.
extern "C" int sentai_tpu_invoke_with_inputs2(uint8_t* uv_buf, uint8_t* y_buf) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  auto* interp = coralmicro::g_interpreter;
  if ((int)interp->inputs().size() < 2) return -5;   // not a dual-input model
  auto* in0 = interp->input_tensor(0);   // UV
  auto* in1 = interp->input_tensor(1);   // Y
  if (!in0 || !in1) return -4;
  uint8_t* const s0 = in0->data.uint8;
  uint8_t* const s1 = in1->data.uint8;
  in0->data.uint8 = uv_buf;
  in1->data.uint8 = y_buf;
  g_sentai_tpu_input_override[0] = uv_buf;   // node input 0 = UV
  g_sentai_tpu_input_override[1] = y_buf;    // node input 1 = Y
  uint32_t t0 = vPortGetRunTimeCounterValue();
  TfLiteStatus rc = interp->Invoke();
  uint32_t t1 = vPortGetRunTimeCounterValue();
  g_sentai_tpu_input_override[0] = nullptr;
  g_sentai_tpu_input_override[1] = nullptr;
  in0->data.uint8 = s0;
  in1->data.uint8 = s1;
  if (rc != kTfLiteOk) return -2;
  return (int)((t1 - t0) / 1000u);
}

extern "C" int sentai_tpu_num_outputs_slot(int slot) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return 0;
  return (int)coralmicro::g_slot_interp[slot]->outputs().size();
}

extern "C" int sentai_tpu_get_output_size_slot(int slot, int idx) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return 0;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return 0;
  return (int)interp->output_tensor(idx)->bytes;
}

extern "C" const void* sentai_tpu_get_output_data_slot(int slot, int idx) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return NULL;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return NULL;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return NULL;
  return interp->output_tensor(idx)->data.data;
}

// Phase 2b raw introspection: shape / type / element-count of a slot's
// output tensor.  Lets a REPL caller iterate the bytes meaningfully
// without doing post-processing in MicroPython (which is too slow / heap
// constrained anyway — the structured post-proc will live in C++).
extern "C" int sentai_tpu_get_output_num_dims_slot(int slot, int idx) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return 0;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return 0;
  return interp->output_tensor(idx)->dims->size;
}

extern "C" int sentai_tpu_get_output_dim_slot(int slot, int idx, int dim) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return 0;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return 0;
  auto* t = interp->output_tensor(idx);
  if (!t || dim < 0 || dim >= t->dims->size) return 0;
  return t->dims->data[dim];
}

extern "C" int sentai_tpu_get_output_type_slot(int slot, int idx) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return -1;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return -1;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return -1;
  return (int)interp->output_tensor(idx)->type;
}

extern "C" int sentai_tpu_output_quant_slot(int slot, int idx,
                                             float* scale, int32_t* zp) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return -1;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return -1;
  auto* interp = coralmicro::g_slot_interp[slot];
  if (idx < 0 || idx >= (int)interp->outputs().size()) return -1;
  auto* t = interp->output_tensor(idx);
  if (!t) return -1;
  *scale = t->params.scale;
  *zp = t->params.zero_point;
  return 0;
}

// Set the input tensor of slot N from a host-supplied buffer.  Used by
// the validation driver to inject a deterministic input across slots
// and confirm 3 distinct output hashes.
extern "C" int sentai_tpu_set_input_slot(int slot,
                                          const uint8_t* data, int len) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return -3;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return -1;
  auto* input = coralmicro::g_slot_interp[slot]->input_tensor(0);
  if (!input) return -4;
  if (len != (int)input->bytes) return -5;
  memcpy(input->data.uint8, data, len);
  return 0;
}

// FNV-1a 32-bit hash over the concatenated output tensors of slot N.
// Used to verify multi-slot independence — 3 distinct hashes from 3
// slots running on the same input prove 3 different models execute.
extern "C" uint32_t sentai_tpu_output_hash_slot(int slot) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (!coralmicro::g_slot_ready[slot] || !coralmicro::g_slot_interp[slot])
    return 0;
  auto* interp = coralmicro::g_slot_interp[slot];
  uint32_t h = 0x811C9DC5u;
  int n = (int)interp->outputs().size();
  for (int oi = 0; oi < n; oi++) {
    auto* t = interp->output_tensor(oi);
    if (!t || !t->data.data) continue;
    const uint8_t* p = (const uint8_t*)t->data.data;
    int len = (int)t->bytes;
    for (int i = 0; i < len; i++) {
      h ^= p[i];
      h *= 0x01000193u;
    }
  }
  return h;
}

// Shared uint8→int8 quantization (in-place).
// Fast path zp==-128: XOR 0x80, 8× unrolled with prefetch.
// General path: clamp(pixel + zp, -128, 127).
extern "C" void sentai_quant_uint8_to_int8(uint8_t* buf, int count, int zp) {
  if (zp == -128) {
    uint32_t* p32 = reinterpret_cast<uint32_t*>(buf);
    int n32 = count / 4;
    constexpr int kPre = 64;  // prefetch 256 bytes ahead
    // Bound the 8x unrolled loop to whole groups of 8 words.  With the
    // former bound (i < n32) a word count that is not a multiple of 8
    // made the last pass write up to 28 bytes past the buffer, and the
    // byte tail below then XORed the last partial group a second time,
    // leaving it unconverted.  Latent for the tensor sizes in use
    // (921600, 460800: multiples of 32).  The byte tail starts at
    // n32_blk * 4, exactly where this loop stops.
    const int n32_blk = n32 & ~7;
    for (int i = 0; i < n32_blk; i += 8) {
      if (i + kPre < n32)
        __builtin_prefetch(&p32[i + kPre], 1, 0);
      p32[i]   ^= 0x80808080u;
      p32[i+1] ^= 0x80808080u;
      p32[i+2] ^= 0x80808080u;
      p32[i+3] ^= 0x80808080u;
      p32[i+4] ^= 0x80808080u;
      p32[i+5] ^= 0x80808080u;
      p32[i+6] ^= 0x80808080u;
      p32[i+7] ^= 0x80808080u;
    }
    for (int i = n32_blk * 4; i < count; i++)
      reinterpret_cast<int8_t*>(buf)[i] =
          static_cast<int8_t>(buf[i] ^ 0x80u);
  } else {
    int8_t* dst = reinterpret_cast<int8_t*>(buf);
    for (int i = 0; i < count; i++) {
      int v = static_cast<int>(buf[i]) + zp;
      if (v < -128) v = -128;
      if (v >  127) v =  127;
      dst[i] = static_cast<int8_t>(v);
    }
  }
}

extern "C" int sentai_tpu_is_ready(void) {
  return coralmicro::g_tpu_ready ? 1 : 0;
}

extern "C" int sentai_tpu_num_outputs(void) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return 0;
  return (int)coralmicro::g_interpreter->outputs().size();
}

extern "C" int sentai_tpu_get_output_size(int idx) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return 0;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return 0;
  return (int)coralmicro::g_interpreter->output_tensor(idx)->bytes;
}

extern "C" const void* sentai_tpu_get_output_data(int idx) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return NULL;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return NULL;
  return coralmicro::g_interpreter->output_tensor(idx)->data.data;
}

extern "C" int sentai_tpu_get_output_num_dims(int idx) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return 0;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return 0;
  return coralmicro::g_interpreter->output_tensor(idx)->dims->size;
}

extern "C" int sentai_tpu_get_output_dim(int idx, int dim) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return 0;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return 0;
  auto* t = coralmicro::g_interpreter->output_tensor(idx);
  if (!t || dim < 0 || dim >= t->dims->size) return 0;
  return t->dims->data[dim];
}

extern "C" int sentai_tpu_get_output_type(int idx) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return -1;
  return (int)coralmicro::g_interpreter->output_tensor(idx)->type;
}

// Get input tensor quantization: scale (float) and zero_point.
// Returns 0 on success, -1 if not ready.
extern "C" int sentai_tpu_input_quant(float* scale, int32_t* zero_point) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  auto* input = coralmicro::g_interpreter->input_tensor(0);
  if (!input) return -1;
  *scale = input->params.scale;
  *zero_point = input->params.zero_point;
  return 0;
}

// Get output tensor quantization: scale (float) and zero_point.
// Returns 0 on success, -1 if not ready/invalid idx.
extern "C" int sentai_tpu_output_quant(int idx, float* scale, int32_t* zero_point) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  if (idx < 0 || idx >= (int)coralmicro::g_interpreter->outputs().size()) return -1;
  auto* t = coralmicro::g_interpreter->output_tensor(idx);
  if (!t) return -1;
  *scale = t->params.scale;
  *zero_point = t->params.zero_point;
  return 0;
}

// Get input tensor type (TfLiteType enum: 9=int8, 3=uint8, 1=float32)
extern "C" int sentai_tpu_input_type(void) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  auto* input = coralmicro::g_interpreter->input_tensor(0);
  if (!input) return -1;
  return (int)input->type;
}

// ---------------------------------------------------------------------------
// YOLO NMS post-processing
// Output tensor expected shape [1, C, N] where C = 4 + num_classes, N = candidates
// bbox format: cx, cy, w, h (normalized 0-1 or pixel coords, auto-detected)
// Returns 0 on success.  out_count receives number of detections written.
// Each detection in out_buf: [x1, y1, x2, y2, conf_permil, class_id] (6 × int16)
// Coordinates are in model input pixel space (0 .. input_w/h).
// ---------------------------------------------------------------------------

namespace {
struct YoloCandidate {
  float x1, y1, x2, y2;
  float score;
  int16_t class_id;
};
static constexpr int kMaxNmsCandidates = 512;
static YoloCandidate g_nms_cand[kMaxNmsCandidates]
    __attribute__((section(".sdram_bss")));
static bool g_nms_sup[kMaxNmsCandidates];
}  // namespace

// ---------------------------------------------------------------------------
// YOLO output layout auto-detection
// ---------------------------------------------------------------------------
// Infers (layout, num_classes, num_anchors) from the output tensor's shape
// dims alone.  Two pre-NMS layouts seen in practice:
//
//   YOLO_V5_LIKE    [1, N, 5+C]   row = [cx, cy, w, h, obj, cls_0..cls_C-1]
//                                 Covers classic YOLOv5 and YOLOv5-enhanced
//                                 variants.  Single-class is the C=1
//                                 degenerate: shape [1, N, 6] with the last
//                                 column being the single class confidence.
//
//   YOLO_V8         [1, 4+C, N]   Ultralytics YOLOv8 family (incl. yolo26n).
//                                 Transposed: bbox rows first, class rows
//                                 after.  No separate objectness column.
//                                 COCO yolo26n.edgetpu_1: C=80, [1, 84, 2100].
//
//   UNKNOWN                       shape doesn't match either pattern
//
// Heuristic: the "anchors" dimension is always far larger than 4+C (hundreds
// to thousands), so whichever of dims[1]/dims[2] is larger is N; the smaller
// one is either 5+C (v5-like) or 4+C (v8).  v5-like has anchors in dims[1]
// (anchors-first), v8 has anchors in dims[2] (anchors-last).

enum class YoloLayout : uint8_t {
    kUnknown   = 0,
    kV5Like    = 1,  // [1, N, 5+C]   — YOLOv5 / YOLOv5-enhanced (our 1-class model)
    kV8        = 2,  // [1, 4+C, N]   — YOLOv8 family (yolo26n COCO)
};

struct YoloInfo {
    YoloLayout layout;
    int num_classes;
    int num_anchors;
};

static YoloInfo yolo_infer_info(const TfLiteTensor* output) {
    YoloInfo o = {YoloLayout::kUnknown, 0, 0};
    if (!output || output->dims->size != 3 || output->dims->data[0] != 1) return o;
    int d1 = output->dims->data[1];
    int d2 = output->dims->data[2];
    // The anchor dimension is the LARGER one in every real yolo export —
    // typical anchor counts range from ~500 to ~25 000, while 4+C or 5+C
    // is at most ~100 (COCO's 80 classes).  So:
    //   v5-like [1, N, 5+C]: dims[1] = N (large), dims[2] = 5+C (small)
    //     → d1 > d2
    //   v8      [1, 4+C, N]: dims[1] = 4+C (small), dims[2] = N (large)
    //     → d2 > d1
    if (d1 > d2 && d2 > 4) {
        // v5-like.  rows = 5+C (includes a separate objectness column).
        int C = d2 - 5;
        if (C >= 1) {
            o.layout      = YoloLayout::kV5Like;
            o.num_classes = C;
            o.num_anchors = d1;
        }
    } else if (d2 > d1 && d1 > 4) {
        // v8.  rows = 4+C (no objectness column, class conf directly).
        int C = d1 - 4;
        if (C >= 1) {
            o.layout      = YoloLayout::kV8;
            o.num_classes = C;
            o.num_anchors = d2;
        }
    }
    return o;
}

// Public C bridge — lets MicroPython introspect the loaded model without
// touching tensor internals.  Returns 0 on success with values filled in;
// negative error otherwise.  Callers may pass nullptr for any out param.
extern "C" int sentai_tpu_output_yolo_info(int* layout_out,
                                           int* num_classes_out,
                                           int* num_anchors_out) {
    if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
    const TfLiteTensor* out = coralmicro::g_interpreter->output_tensor(0);
    YoloInfo info = yolo_infer_info(out);
    if (layout_out)      *layout_out      = (int)info.layout;
    if (num_classes_out) *num_classes_out = info.num_classes;
    if (num_anchors_out) *num_anchors_out = info.num_anchors;
    return (info.layout == YoloLayout::kUnknown) ? -2 : 0;
}

// Headless YOLOv5 p3p4 decode (port of experiments/s236_model_speed_sweep_640x480/
// host_decode.py, the reference decoder used for every host-side mAP of these models):
// output k = [1, gh, gw, 5+C] raw logits [tx, ty, tw, th, obj, cls...]; stride =
// in_h / gh (480/30 = 16 for P4, 480/60 = 8 for P3), one anchor per level of
// 2*stride px (32 / 16); x = (sig(tx)*2 - 0.5 + gx)*stride, w = (sig(tw)*2)^2*anchor,
// conf = sig(obj) * sig(best class).  The sigmoid of the dequantised value is a
// 256-entry table per head (the logits are 8-bit), so the decode costs ~7k table
// look-ups per frame, no expf in the loop.  Fills g_nms_cand in input pixels,
// returns the candidate count.
// EXP-s274 step b2: async post-processing.  When set (by sentai_tpu_detect_from,
// PostTask only), the head decoder reads output k from this snapshot instead of
// the live output tensor, which the next invoke is already overwriting.  Only the
// headless (4-D grid heads) path honours it; the caller checks the model kind.
static const uint8_t* s_det_src_override[4] = {nullptr, nullptr, nullptr, nullptr};

// Copy every output tensor of the slot-0 interpreter into dst (back to back) and
// return the per-output pointers.  Returns the number of outputs copied, -1 not
// ready, -2 dst too small, -3 not a 4-D heads model (async post not applicable).
extern "C" int sentai_tpu_snapshot_outputs(uint8_t* dst, int cap,
                                           const uint8_t** srcs, int max_srcs) {
  using namespace coralmicro;
  if (!g_tpu_ready || !g_interpreter) return -1;
  const int n = (int)g_interpreter->outputs().size();
  if (n < 1 || n > max_srcs || n > 4) return -2;
  int off = 0;
  for (int k = 0; k < n; ++k) {
    const TfLiteTensor* t = g_interpreter->output_tensor(k);
    if (!t || !t->data.data || t->dims->size != 4) return -3;
    const int len = (int)t->bytes;
    if (off + len > cap) return -2;
    memcpy(dst + off, t->data.data, (size_t)len);
    srcs[k] = dst + off;
    off += (len + 31) & ~31;
  }
  return n;
}

static StaticSemaphore_t s_tpu_detect_mu_buf;
static SemaphoreHandle_t s_tpu_detect_mu = nullptr;

static bool tpu_detect_lock(void) {
  if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return true;
  if (__atomic_load_n(&s_tpu_detect_mu, __ATOMIC_ACQUIRE) == nullptr) {
    taskENTER_CRITICAL();
    if (s_tpu_detect_mu == nullptr) {
      SemaphoreHandle_t m = xSemaphoreCreateMutexStatic(&s_tpu_detect_mu_buf);
      __atomic_store_n(&s_tpu_detect_mu, m, __ATOMIC_RELEASE);
    }
    taskEXIT_CRITICAL();
  }
  SemaphoreHandle_t mu = __atomic_load_n(&s_tpu_detect_mu, __ATOMIC_ACQUIRE);
  return mu != nullptr && xSemaphoreTake(mu, pdMS_TO_TICKS(200)) == pdTRUE;
}

static void tpu_detect_unlock(void) {
  if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return;
  SemaphoreHandle_t mu = __atomic_load_n(&s_tpu_detect_mu, __ATOMIC_ACQUIRE);
  if (mu != nullptr) (void)xSemaphoreGive(mu);
}

static int tpu_detect_impl(const uint8_t* const* srcs, int n,
                           int conf_permil, int iou_permil, int max_dets,
                           int16_t* out_buf, int* out_count);

extern "C" int sentai_tpu_detect_from(const uint8_t* const* srcs, int n,
                                      int conf_permil, int iou_permil, int max_dets,
                                      int16_t* out_buf, int* out_count) {
  if (!out_count) return -1;
  *out_count = 0;
  if (!tpu_detect_lock()) return -11;
  const int rc = tpu_detect_impl(srcs, n, conf_permil, iou_permil, max_dets,
                                 out_buf, out_count);
  tpu_detect_unlock();
  return rc;
}

extern "C" int sentai_tpu_detect(int conf_permil, int iou_permil,
                                 int max_dets,
                                 int16_t* out_buf, int* out_count) {
  if (!out_count) return -1;
  *out_count = 0;
  // External/REPL callers must not collide with PostTask/InferTask's shared
  // NMS buffers (g_nms_cand / s_det_src_override) while the pipeline runs.
  if (sentai_detection_is_running()) return -1;
  if (!tpu_detect_lock()) return -11;
  const int rc = tpu_detect_impl(nullptr, 0, conf_permil, iou_permil, max_dets,
                                 out_buf, out_count);
  tpu_detect_unlock();
  return rc;
}

static int yolo_decode_heads(float conf_thr, int in_h, int in_w) {
  using namespace coralmicro;
  (void)in_w;
  int num_cand = 0;
  static float lut[256];
  const int n_out = (int)g_interpreter->outputs().size();
  for (int k = 0; k < n_out && num_cand < kMaxNmsCandidates; ++k) {
    const TfLiteTensor* t = g_interpreter->output_tensor(k);
    if (!t || t->dims->size != 4 || t->dims->data[0] != 1) continue;
    const int gh = t->dims->data[1], gw = t->dims->data[2], ch = t->dims->data[3];
    const int C = ch - 5;
    if (C < 1 || gh <= 0 || gw <= 0) continue;
    const float stride = (float)in_h / (float)gh;
    const float anchor = 2.0f * stride;
    const float scale = t->params.scale;
    const int zp = t->params.zero_point;
    const bool is_u8 = (t->type == kTfLiteUInt8);
    for (int q = 0; q < 256; ++q) {
      const int raw = is_u8 ? q : (int)(int8_t)(uint8_t)q;
      lut[q] = 1.0f / (1.0f + expf(-scale * (float)(raw - zp)));
    }
    const uint8_t* u = (k < 4 && s_det_src_override[k]) ? s_det_src_override[k]
                       : reinterpret_cast<const uint8_t*>(t->data.data);
    for (int gy = 0; gy < gh && num_cand < kMaxNmsCandidates; ++gy) {
      for (int gx = 0; gx < gw && num_cand < kMaxNmsCandidates; ++gx) {
        const uint8_t* p = u + ((size_t)gy * gw + gx) * ch;
        const float obj = lut[p[4]];
        float best = -1.0f; int best_c = 0;
        for (int c = 0; c < C; ++c) {
          const float v = lut[p[5 + c]];
          if (v > best) { best = v; best_c = c; }
        }
        const float cf = obj * best;
        if (cf < conf_thr) continue;
        const float x = (lut[p[0]] * 2.0f - 0.5f + (float)gx) * stride;
        const float y = (lut[p[1]] * 2.0f - 0.5f + (float)gy) * stride;
        const float w2 = lut[p[2]] * 2.0f, h2 = lut[p[3]] * 2.0f;
        const float w = w2 * w2 * anchor, h = h2 * h2 * anchor;
        g_nms_cand[num_cand++] = {x - w * 0.5f, y - h * 0.5f, x + w * 0.5f, y + h * 0.5f, cf, (int16_t)best_c};
      }
    }
  }
  return num_cand;
}

static int tpu_detect_impl(const uint8_t* const* srcs, int n,
                           int conf_permil, int iou_permil,
                           int max_dets,
                           int16_t* out_buf, int* out_count) {
  using namespace coralmicro;
  *out_count = 0;
  if (!g_tpu_ready || !g_interpreter) return -1;
  for (int k = 0; k < 4; ++k) {
    s_det_src_override[k] = (srcs && k < n) ? srcs[k] : nullptr;
  }
  struct OverrideClear {
    ~OverrideClear() {
      for (int k = 0; k < 4; ++k) s_det_src_override[k] = nullptr;
    }
  } clear_guard;

  auto* output = g_interpreter->output_tensor(0);
  if (!output) return -2;

  // Model input geometry = the LARGEST input tensor: the dual-input YUV420 models
  // carry UV [1,240,320,2] at index 0 and Y [1,480,640,1] at index 1.
  int in_h = 0, in_w = 0;
  for (size_t k = 0; k < g_interpreter->inputs().size(); ++k) {
    auto* t = g_interpreter->input_tensor(k);
    if (t && t->dims->size == 4) {
      if (t->dims->data[1] > in_h) in_h = t->dims->data[1];
      if (t->dims->data[2] > in_w) in_w = t->dims->data[2];
    }
  }
  if (in_h <= 0 || in_w <= 0) return -2;

  float conf_thr = conf_permil / 1000.0f;
  float iou_thr  = iou_permil  / 1000.0f;

  int num_cand = 0;
  float max_coord = 0.0f;

  YoloInfo info = {YoloLayout::kUnknown, 0, 0};
  float scale = 0.0f;
  int zp = 0;
  int N = 0, C = 0;
  // Headless exports (every iarna / yuv420 model on the card since 2026-04): two raw
  // grid heads [1,gh,gw,5+C] instead of one decoded [1,N,5+C] tensor.  Until build
  // 1767 this function returned -2 for them and the pipeline published 0 detections
  // for every frame (found by EXP-s269, 2026-11-02).
  const bool heads = (output->dims->size == 4);
  if (!heads) {
    if (output->dims->size != 3) return -2;
    info = yolo_infer_info(output);
    if (info.layout == YoloLayout::kUnknown) return -3;
    scale = output->params.scale;
    zp = output->params.zero_point;
    N = info.num_anchors;
    C = info.num_classes;
  }

  if (heads) {
    num_cand = yolo_decode_heads(conf_thr, in_h, in_w);
    max_coord = (float)in_w;   // candidates are already in input pixels
  } else if (info.layout == YoloLayout::kV5Like) {
    // [1, N, 5+C] — rows contiguous in memory.  Row layout:
    //   bytes 0..3   = cx, cy, w, h
    //   byte 4       = objectness
    //   bytes 5..4+C = per-class conf (take argmax)
    // Read as uint8 when the tensor is uint8-quantised, int8 otherwise.
    const int row_bytes = 5 + C;
    const bool is_u8 = (output->type == kTfLiteUInt8);
    const uint8_t* u = reinterpret_cast<const uint8_t*>(output->data.data);
    const int8_t*  s = reinterpret_cast<const int8_t *>(output->data.data);
    for (int j = 0; j < N && num_cand < kMaxNmsCandidates; j++) {
      int base = j * row_bytes;
      auto q = [&](int k) -> float {
          int raw = is_u8 ? (int)u[base + k] : (int)s[base + k];
          return scale * (raw - zp);
      };
      float obj = q(4);
      float best_cls_conf = -1e9f;
      int   best_cls_id   = 0;
      for (int c = 0; c < C; c++) {
          float v = q(5 + c);
          if (v > best_cls_conf) { best_cls_conf = v; best_cls_id = c; }
      }
      float cf = obj * best_cls_conf;
      if (cf < conf_thr) continue;

      float cx = q(0), cy = q(1), bw = q(2), bh = q(3);
      float x1 = cx - bw * 0.5f, y1 = cy - bh * 0.5f;
      float x2 = cx + bw * 0.5f, y2 = cy + bh * 0.5f;
      if (x2 > max_coord) max_coord = x2;
      if (y2 > max_coord) max_coord = y2;
      g_nms_cand[num_cand++] = {x1, y1, x2, y2, cf, (int16_t)best_cls_id};
    }
  } else {
    // kV8: [1, 4+C, N] — column j is one anchor; row c across all j.
    const int8_t* data = reinterpret_cast<const int8_t*>(output->data.data);
    const int CC = 4 + C;  // rows
    for (int j = 0; j < N && num_cand < kMaxNmsCandidates; j++) {
      float best_score = -1e9f;
      int best_cls = 0;
      for (int c = 4; c < CC; c++) {
        float v = scale * ((int)data[c * N + j] - zp);
        if (v > best_score) { best_score = v; best_cls = c - 4; }
      }
      if (best_score < conf_thr) continue;

      float cx = scale * ((int)data[0 * N + j] - zp);
      float cy = scale * ((int)data[1 * N + j] - zp);
      float bw = scale * ((int)data[2 * N + j] - zp);
      float bh = scale * ((int)data[3 * N + j] - zp);
      float x1 = cx - bw * 0.5f, y1 = cy - bh * 0.5f;
      float x2 = cx + bw * 0.5f, y2 = cy + bh * 0.5f;
      if (x2 > max_coord) max_coord = x2;
      if (y2 > max_coord) max_coord = y2;
      g_nms_cand[num_cand++] = {x1, y1, x2, y2, best_score, (int16_t)best_cls};
    }
  }

  if (num_cand == 0) return 0;

  // Auto-detect normalized (0-1) vs pixel-space coords
  // If the largest coordinate < 2.0 then values are normalized → scale to input dims
  float coord_sx = (max_coord < 2.0f) ? (float)in_w : 1.0f;
  float coord_sy = (max_coord < 2.0f) ? (float)in_h : 1.0f;

  // Phase 2: insertion sort by score descending (small N, stack-friendly)
  for (int i = 1; i < num_cand; i++) {
    YoloCandidate key = g_nms_cand[i];
    int j = i - 1;
    while (j >= 0 && g_nms_cand[j].score < key.score) {
      g_nms_cand[j + 1] = g_nms_cand[j]; j--;
    }
    g_nms_cand[j + 1] = key;
  }

  // Phase 3: greedy NMS (class-aware)
  memset(g_nms_sup, 0, sizeof(bool) * num_cand);
  int count = 0;

  for (int i = 0; i < num_cand && count < max_dets; i++) {
    if (g_nms_sup[i]) continue;
    auto& d = g_nms_cand[i];

    // Scale & clamp to model input pixel space
    float sx1 = d.x1 * coord_sx; if (sx1 < 0) sx1 = 0;
    float sy1 = d.y1 * coord_sy; if (sy1 < 0) sy1 = 0;
    float sx2 = d.x2 * coord_sx; if (sx2 > in_w) sx2 = (float)in_w;
    float sy2 = d.y2 * coord_sy; if (sy2 > in_h) sy2 = (float)in_h;

    out_buf[count * 6 + 0] = (int16_t)(sx1 + 0.5f);
    out_buf[count * 6 + 1] = (int16_t)(sy1 + 0.5f);
    out_buf[count * 6 + 2] = (int16_t)(sx2 + 0.5f);
    out_buf[count * 6 + 3] = (int16_t)(sy2 + 0.5f);
    out_buf[count * 6 + 4] = (int16_t)(d.score * 1000.0f + 0.5f);
    out_buf[count * 6 + 5] = d.class_id;
    count++;

    // Suppress overlapping detections of the same class
    float area_i = (sx2 - sx1) * (sy2 - sy1);
    for (int j = i + 1; j < num_cand; j++) {
      if (g_nms_sup[j]) continue;
      if (g_nms_cand[j].class_id != d.class_id) continue;

      float jx1 = g_nms_cand[j].x1 * coord_sx;
      float jy1 = g_nms_cand[j].y1 * coord_sy;
      float jx2 = g_nms_cand[j].x2 * coord_sx;
      float jy2 = g_nms_cand[j].y2 * coord_sy;

      float xx1 = (sx1 > jx1) ? sx1 : jx1;
      float yy1 = (sy1 > jy1) ? sy1 : jy1;
      float xx2 = (sx2 < jx2) ? sx2 : jx2;
      float yy2 = (sy2 < jy2) ? sy2 : jy2;
      float iw  = (xx2 > xx1) ? (xx2 - xx1) : 0;
      float ih  = (yy2 > yy1) ? (yy2 - yy1) : 0;
      float inter = iw * ih;
      float area_j = (jx2 - jx1) * (jy2 - jy1);
      float iou = inter / (area_i + area_j - inter + 1e-6f);
      if (iou > iou_thr) g_nms_sup[j] = true;
    }
  }

  *out_count = count;
  if (sentai_verbose_get()) {
    printf("NMS: %d/%d candidates, %d detections (conf>%d%% iou>%d%%)\r\n",
           num_cand, N, count, conf_permil / 10, iou_permil / 10);
  }
  return 0;
}

// W24-T11: byte size of input tensor `idx` of the main interpreter (-1 if
// not loaded / out of range).  PrepTask uses it to check that a dual-input
// YUV420 model matches the runtime camera geometry before staging planes.
extern "C" int sentai_get_input_bytes(int idx) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  if (idx < 0 || (size_t)idx >= coralmicro::g_interpreter->inputs().size()) return -1;
  auto* t = coralmicro::g_interpreter->input_tensor(idx);
  return t ? (int)t->bytes : -1;
}

extern "C" int sentai_get_tensor_info(int* w, int* h, int* ch,
                                       uint8_t** buf, int* type, int* zp) {
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;
  auto* input = coralmicro::g_interpreter->input_tensor(0);
  if (!input || input->dims->size < 4) return -2;
  *h  = input->dims->data[1];
  *w  = input->dims->data[2];
  *ch = input->dims->data[3];
  *buf = tflite::GetTensorData<uint8_t>(input);
  *type = static_cast<int>(input->type);
  *zp   = input->params.zero_point;
  return 0;
}
