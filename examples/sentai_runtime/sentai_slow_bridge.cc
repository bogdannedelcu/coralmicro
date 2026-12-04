// sentai_slow_bridge.cc — Large, rarely-called functions extracted from
// sentai_runtime.cc so the linker can place them in OCRAM (.sentai_slow)
// instead of the 252KB ITCM (.text) region.
//
// Functions here: sentai_load_model, sentai_load_image, sentai_save_output
//
// NOTE: GCC 9 ARM ignores __attribute__((section())) on extern "C" functions.
// The ONLY way to move code to OCRAM is via a separate .cc file with linker
// script glob rules.

#include <cctype>
#include <csetjmp>
#include <cstdio>
#include <cstring>
#include <new>     // std::nothrow for safe `new` on newlib_nano (no exceptions)
#include <vector>

extern "C" {
#include "third_party/nxp/rt1176-sdk/middleware/libjpeg/inc/jpeglib.h"
}
#undef FAR

#include "libs/base/filesystem.h"
#include "libs/base/fx_user_fs.h"
#include "libs/tpu/edgetpu_manager.h"
#include "libs/tpu/edgetpu_op.h"
#include "libs/tpu/edgetpu_task.h"   // s240: EdgeTpuTask::SetPower for wedge recovery
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_error_reporter.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_interpreter.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_mutable_op_resolver.h"

#include "sentai_error.h"
#include "sentai_health.h"   // W24-T7: TPU presence after a recover
#include "sentai_vision_common.h"

extern "C" {
#include "detection_task.h"
}

// ---- External state defined in sentai_runtime.cc ----
namespace coralmicro {
constexpr int kNumTpuSlots = 3;
constexpr int kSlotArenaSize = 2 * 1024 * 1024;
extern uint8_t tensor_arena[];
extern tflite::MicroInterpreter* g_interpreter;
extern volatile bool g_tpu_ready;
extern std::vector<uint8_t>* g_model_data;
extern uint8_t* g_slot_arena[kNumTpuSlots];
extern tflite::MicroInterpreter* g_slot_interp[kNumTpuSlots];
extern std::vector<uint8_t>* g_slot_model_data[kNumTpuSlots];
extern volatile bool g_slot_ready[kNumTpuSlots];
extern std::shared_ptr<EdgeTpuContext> g_tpu_context;
extern PerformanceMode g_tpu_mode;  // runtime-selectable Edge TPU clock (see sentai_runtime.cc)
}  // namespace coralmicro

static constexpr int kTensorArenaSize = 8 * 1024 * 1024;

extern "C" void sentai_quant_uint8_to_int8(uint8_t* buf, int count, int zp);

// ---- sentai_load_model ----

// Forward decl: invalidate the descriptor cache in edgetpu_executable.cc
// whenever a new model is loaded — a new package has a new (this, token)
// identity and must upload its parameters + instructions afresh.
extern "C" void sentai_tpu_desc_cache_invalidate(void);

// s240: remember the last-loaded model path so the TPU wedge-recovery
// (sentai_tpu_recover) can re-upload the same model after a power-cycle.
static char g_current_model_path[160] = {0};
// OP-S10-W27: remember auxiliary slot paths (slots 1..kNumTpuSlots-1) for
// persist-on-sleep restore and idempotent load_slot().
static char g_slot_model_path[coralmicro::kNumTpuSlots][160] = {{0}};

extern "C" int sentai_tpu_slot_is_ready(int slot) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  if (slot == 0) return (coralmicro::g_tpu_ready && coralmicro::g_interpreter) ? 1 : 0;
  return (coralmicro::g_slot_ready[slot] && coralmicro::g_slot_interp[slot]) ? 1 : 0;
}

extern "C" int sentai_tpu_get_slot_path(int slot, char* out, int max_len) {
  if (!out || max_len <= 0 || slot < 0 || slot >= coralmicro::kNumTpuSlots) return 0;
  const char* src = (slot == 0) ? g_current_model_path : g_slot_model_path[slot];
  if (!src || src[0] == '\0') {
    out[0] = '\0';
    return 0;
  }
  strncpy(out, src, (size_t)(max_len - 1));
  out[max_len - 1] = '\0';
  return (int)strlen(out);
}

// s240/YUV420: set to 1 by the loader when the model has >=2 inputs (dual-input
// YUV420 = UV + Y).  Read by detection_task.cc's PrepTask/InferTask.
extern "C" { volatile int g_sentai_yuv_dual = 0; }

// W24-T7: set only by sentai_tpu_recover_in_pipeline() so InferTask itself
// may rebuild the interpreter while the pipeline is "running".  Safe because
// the caller IS the only invoker, and PrepTask is blocked on the semaphores
// InferTask stops giving for the duration (same model -> same arena layout).
static volatile int g_sentai_tpu_reload_from_pipeline = 0;

// W24-T9: set by the executable when a transfer inside Invoke failed (the
// device is then mid-protocol); cleared by the rail power-cycle below or in
// sentai_tpu_recover().  g_sentai_tpu_in_recover suppresses the double
// power-cycle when recover() itself calls sentai_load_model().
extern "C" volatile uint32_t g_sentai_tpu_desync_pending;
extern "C" volatile uint32_t g_sentai_tpu_desync_count;
static volatile int g_sentai_tpu_in_recover = 0;

static void sentai_tpu_rail_power_cycle(void) {
  auto* tpu = coralmicro::EdgeTpuTask::GetSingleton();
  tpu->SetPower(false);
  vTaskDelay(pdMS_TO_TICKS(50));
  tpu->SetPower(true);
  vTaskDelay(pdMS_TO_TICKS(250));   // let USB re-enumerate to kConnected
  g_sentai_tpu_desync_pending = 0;
}

// TPU-C1: Keep slot-0 mirrors (g_slot_interp[0], g_slot_model_data[0],
// g_slot_ready[0]) strictly synchronized with g_interpreter / g_model_data /
// g_tpu_ready on every teardown and recreation so slot-0 APIs can never
// dereference a dangling interpreter pointer.
static void slot0_teardown_interp(void) {
  coralmicro::g_tpu_ready = false;
  coralmicro::g_slot_ready[0] = false;
  auto* old_interp = coralmicro::g_interpreter;
  coralmicro::g_interpreter = nullptr;
  coralmicro::g_slot_interp[0] = nullptr;
  __sync_synchronize();
  if (old_interp) {
    delete old_interp;
  }
}

static void slot0_teardown_model_data(bool unregister_packages) {
  auto* old_data = coralmicro::g_model_data;
  coralmicro::g_model_data = nullptr;
  coralmicro::g_slot_model_data[0] = nullptr;
  __sync_synchronize();
  if (old_data) {
    if (unregister_packages) {
      coralmicro::EdgeTpuManager::GetSingleton()->UnregisterPackagesInRange(
          old_data->data(), old_data->size());
    }
    delete old_data;
  }
}

static void slot0_publish_ready(const char* path) {
  coralmicro::g_slot_interp[0]     = coralmicro::g_interpreter;
  coralmicro::g_slot_model_data[0] = coralmicro::g_model_data;
  __sync_synchronize();
  coralmicro::g_slot_ready[0]      = true;
  coralmicro::g_tpu_ready          = true;
  if (path && path != g_slot_model_path[0]) {
    strncpy(g_slot_model_path[0], path, sizeof(g_slot_model_path[0]) - 1);
    g_slot_model_path[0][sizeof(g_slot_model_path[0]) - 1] = '\0';
  }
}

extern "C" int sentai_load_model(const char* path) {
  if (sentai_detection_is_running() && !g_sentai_tpu_reload_from_pipeline) {
    printf("ERROR: stop detection pipeline before loading a new model\r\n");
    return -10;
  }
  // OP-S10-W27: idempotent no-op when the exact model is already loaded and
  // healthy (e.g. restored in C by Wave-2 wakeup before main.py runs).
  if (coralmicro::g_tpu_ready && coralmicro::g_interpreter &&
      !g_sentai_tpu_desync_pending && !g_sentai_tpu_in_recover &&
      !g_sentai_tpu_reload_from_pipeline &&
      path && path[0] != '\0' && strcmp(path, g_current_model_path) == 0) {
    slot0_publish_ready(g_current_model_path);
    return 0;
  }
  // W24-T9: a model switch on a desynchronised Edge TPU wedges it (s257
  // model_switch_stress: the SAME model kept running after a single
  // instruction-URB timeout, the NEXT model failed every invoke until a
  // power-cycle).  Resync the device first; costs ~300 ms, only after a
  // failure, never on the hot path.
  if (g_sentai_tpu_desync_pending && !g_sentai_tpu_in_recover) {
    SERR_LOG(SERR_TPU_RESYNC_AT_LOAD, g_sentai_tpu_desync_count);
    printf("[tpu] load: earlier invoke transfer failed (%lu); power-cycling "
           "the Edge TPU before loading %s\r\n",
           (unsigned long)g_sentai_tpu_desync_count, path ? path : "?");
    slot0_teardown_interp();
    coralmicro::g_tpu_context.reset();   // drops its power ref first
    sentai_tpu_rail_power_cycle();
  }
  if (path && path != g_current_model_path) {
    strncpy(g_current_model_path, path, sizeof(g_current_model_path) - 1);
    g_current_model_path[sizeof(g_current_model_path) - 1] = '\0';
  }
  slot0_teardown_interp();
  // W24-T6: the custom-op packages are keyed by the address of the custom-op
  // buffer inside g_model_data; drop THIS model's packages before that buffer
  // is freed so a new model at the same address cannot be served the old
  // executable (and so the per-load EdgeTpuPackage leak stops).  Slot 1..2
  // models keep their packages (per-range, see edgetpu_manager.h).
  sentai_tpu_desc_cache_invalidate();  // always invalidate on (re)load
  slot0_teardown_model_data(/*unregister_packages=*/true);
  if (!coralmicro::g_tpu_context) {
    // If the context was lost (EdgeTPU USB re-enumerated, brownout,
    // etc.), Main()'s one-shot OpenDevice() won't run again because
    // that task is parked.  Retry from here: try OpenDevice() every
    // second for up to 15 s so a transient USB blip doesn't brick
    // model loading.  The coralmicro::EdgeTpuManager singleton
    // internally debounces repeat opens — calling it on an already-
    // live device is a no-op returning the existing context.
    // W24-T7: OpenDevice itself is bounded (3 s per call); 4 tries keeps the
    // whole load under ~16 s so an in-pipeline auto-recover attempt and a
    // REPL tpu.load/recover can never hang indefinitely.
    printf("Waiting for EdgeTPU init");
    const int kOpenTries = 4;
    for (int i = 0; i < kOpenTries && !coralmicro::g_tpu_context; i++) {
      coralmicro::g_tpu_context =
          coralmicro::EdgeTpuManager::GetSingleton()->OpenDevice(
              coralmicro::g_tpu_mode);
      if (coralmicro::g_tpu_context) break;
      printf(".");
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
    printf("\r\n");
    if (!coralmicro::g_tpu_context) {
      SERR_LOG(SERR_TPU_OPEN_TIMEOUT, (uint32_t)kOpenTries);
      printf("ERROR: EdgeTPU not initialized after %d tries (~16 s)\r\n", kOpenTries);
      printf("  Check: is EdgeTPU connected? Try sentai.tpu.recover() or a board power-cycle.\r\n");
      return -1;
    }
    printf("EdgeTPU ready!\r\n");
  }

  // Null-safe `new` (newlib_nano builds without exceptions).
  coralmicro::g_model_data = new(std::nothrow) std::vector<uint8_t>();
  if (!coralmicro::g_model_data) {
    SERR_LOG(SERR_TPU_SLOT_VEC, 0u);
    return -6;
  }
  if (!coralmicro::LfsUserReadFile(path, coralmicro::g_model_data)) {
    SERR_LOG(SERR_TPU_MODEL_LOAD, 0u);
    printf("ERROR: Failed to load %s\r\n", path);
    delete coralmicro::g_model_data;
    coralmicro::g_model_data = nullptr;
    return -2;
  }
  printf("Model loaded: %lu bytes\r\n",
         (unsigned long)coralmicro::g_model_data->size());

  static tflite::MicroErrorReporter error_reporter;
  static tflite::MicroMutableOpResolver<7> resolver;
  static bool resolver_init = false;
  if (!resolver_init) {
    resolver.AddCustom(coralmicro::kCustomOp, coralmicro::RegisterCustomOp());
    resolver.AddTranspose();
    resolver.AddReshape();
    resolver.AddConcatenation();
    resolver.AddLogistic();
    resolver.AddQuantize();
    resolver.AddDequantize();
    resolver_init = true;
  }

  coralmicro::g_interpreter = new(std::nothrow) tflite::MicroInterpreter(
      tflite::GetModel(coralmicro::g_model_data->data()), resolver,
      coralmicro::tensor_arena, kTensorArenaSize, &error_reporter);
  if (!coralmicro::g_interpreter) {
    SERR_LOG(SERR_TPU_SLOT_INTERP, 0u);
    delete coralmicro::g_model_data;
    coralmicro::g_model_data = nullptr;
    return -7;
  }

  if (coralmicro::g_interpreter->AllocateTensors() != kTfLiteOk) {
    SERR_LOG(SERR_TPU_ALLOC_TENSORS, 0u);
    printf("ERROR: AllocateTensors() failed\r\n");
    slot0_teardown_interp();
    return -3;
  }

  // s240/YUV420: accept multi-input models (e.g. dual-input YUV420 = UV + Y).
  // Single-input RGB models still work unchanged.  Reject only 0 inputs.
  const int n_in = (int)coralmicro::g_interpreter->inputs().size();
  if (n_in < 1) {
    printf("ERROR: Model has no input tensor\r\n");
    slot0_teardown_interp();
    return -4;
  }

  auto type_name = [](TfLiteType t) -> const char* {
    switch (t) {
      case kTfLiteFloat32: return "float32";
      case kTfLiteInt32:   return "int32";
      case kTfLiteUInt8:   return "uint8";
      case kTfLiteInt8:    return "int8";
      case kTfLiteInt16:   return "int16";
      case kTfLiteFloat16: return "float16";
      default:             return "unknown";
    }
  };

  printf("Inputs: %d\r\n", n_in);
  for (int ii = 0; ii < n_in; ii++) {
    auto* input = coralmicro::g_interpreter->input_tensor(ii);
    printf("  in[%d] %s[", ii, type_name(input->type));
    for (int i = 0; i < input->dims->size; i++)
      printf("%s%ld", i ? "," : "", (long)input->dims->data[i]);
    printf("] (%ld bytes)  scale=%.8f zp=%d\r\n", (long)input->bytes,
           (double)input->params.scale, (int)input->params.zero_point);
  }
  // s240/YUV420: a 2-input model is the dual-input YUV420 net (UV + Y).  Flag it
  // so PrepTask produces Y+UV via PXP (no RGB scale/quant) and InferTask binds
  // both tensors.  Requires the camera in yuv_mode(1) so `raw` is XYUV8888.
  g_sentai_yuv_dual = (n_in >= 2) ? 1 : 0;

  int num_out = (int)coralmicro::g_interpreter->outputs().size();
  printf("Outputs: %d\r\n", num_out);
  for (int oi = 0; oi < num_out; oi++) {
    auto* t = coralmicro::g_interpreter->output_tensor(oi);
    printf("  [%d] %s[", oi, type_name(t->type));
    for (int i = 0; i < t->dims->size; i++)
      printf("%s%ld", i ? "," : "", (long)t->dims->data[i]);
    printf("] (%ld bytes)\r\n", (long)t->bytes);
    printf("      quant: scale=%.8f  zero_point=%d\r\n",
           (double)t->params.scale, (int)t->params.zero_point);
  }

  printf("Arena used: %lu / %d KB\r\n",
         (unsigned long)(coralmicro::g_interpreter->arena_used_bytes() / 1024),
         kTensorArenaSize / 1024);

  slot0_publish_ready(g_current_model_path);

  vision_set_model_name(path);
  printf("Model name: %s\r\n", vision_get_model_name());

  return 0;
}

// ---- sentai_tpu_set_mode: change Edge TPU clock at runtime (energy sweep) ----
//
// applsci energy paper, WS0 transfer-bound test.  Arg: 0=kLow(63) 1=kMedium(125)
// 2=kHigh(250) 3=kMax(500) MHz.  Tears down the interpreter + releases the TPU
// context so the device actually closes (EdgeTpuManager debounces repeat opens on
// a live device — only a full release lets a re-OpenDevice apply a new clock),
// re-opens at the requested clock, then reloads the current model on it.
//
// Hardware note (unit 58eb): power-cycling the Edge TPU rail (kEdgeTpuPmic=0 on
// context release) can glitch shared I2C5 into kStatus_LPI2C_Busy (900), causing
// subsequent sentai.imu.read() calls to fail until reboot.  Normal mission code
// should keep the boot-default mode 3 (500 MHz), where IMU + dual cameras + TPU
// coexist cleanly with zero I2C5 faults.
extern "C" int sentai_tpu_set_mode(int m) {
  if (sentai_detection_is_running()) {
    printf("ERROR: stop detection pipeline before changing TPU clock\r\n");
    return -10;
  }
  coralmicro::PerformanceMode mode;
  switch (m) {
    case 0:  mode = coralmicro::PerformanceMode::kLow;    break;
    case 1:  mode = coralmicro::PerformanceMode::kMedium; break;
    case 2:  mode = coralmicro::PerformanceMode::kHigh;   break;
    default: mode = coralmicro::PerformanceMode::kMax;    break;
  }
  // OP-S10-W27: idempotent no-op if Edge TPU is already open at this clock.
  if (coralmicro::g_tpu_context && coralmicro::g_tpu_mode == mode) {
    return 0;
  }
  slot0_teardown_interp();
  sentai_tpu_desc_cache_invalidate();
  slot0_teardown_model_data(/*unregister_packages=*/true);
  coralmicro::g_tpu_context.reset();  // drop the last strong ref -> device closes
  coralmicro::g_tpu_mode = mode;
  coralmicro::g_tpu_context =
      coralmicro::EdgeTpuManager::GetSingleton()->OpenDevice(mode);
  if (!coralmicro::g_tpu_context) {
    printf("ERROR: re-open EdgeTPU at mode %d failed\r\n", m);
    return -1;
  }
  printf("Edge TPU clock -> mode %d\r\n", (int)mode);
  if (g_current_model_path[0]) return sentai_load_model(g_current_model_path);
  return 0;
}

// ---- sentai_tpu_recover: PMIC power-cycle + re-enumerate + reload ----
//
// s240 wedge recovery.  When the EdgeTPU wedges under sustained load (SEMC
// contention -> URB timeout cascade; see tpu-usb-wedge-mechanism memory), the
// ONLY safe reset is a full hardware power-cycle — cancelling an in-flight USB
// transfer corrupts the TPU silicon (needs reflash).  Here we:
//   1. tear down the stale interpreter + context (drops the power ref),
//   2. force the EdgeTPU power rail off then on via the PMIC/GPIO
//      (EdgeTpuTask::SetPower -> kEdgeTpuPmic + kEdgeTpuReset, waits PGOOD),
//      which triggers automatic USB re-enumeration (kAttach -> kConnected),
//   3. reload the last model (sentai_load_model re-runs OpenDevice + rebuilds
//      the interpreter + re-uploads the executable to the fresh TPU).
// Caller MUST have stopped the detection pipeline first (refused with -10
// while running, unless called internally via sentai_tpu_recover_in_pipeline).
// Returns 0 on success, sentai_load_model's rc<0 else, -20 if no model loaded.
extern "C" int sentai_tpu_recover(void) {
  if (sentai_detection_is_running() && !g_sentai_tpu_reload_from_pipeline) {
    printf("ERROR: stop detection pipeline before recovering EdgeTPU\r\n");
    return -10;
  }
  if (g_current_model_path[0] == '\0') {
    printf("TPU recover: no model was loaded; nothing to restore\r\n");
    return -20;
  }
  printf("TPU recover: power-cycling EdgeTPU + reloading %s\r\n",
         g_current_model_path);

  // 1. Block invokes and tear down the wedged context/interpreter + slot-0 mirror.
  slot0_teardown_interp();
  sentai_tpu_desc_cache_invalidate();
  slot0_teardown_model_data(/*unregister_packages=*/true);
  // Releasing the context drops its power ref (dtor -> SetPower(false)).
  coralmicro::g_tpu_context.reset();

  // 2. Force a clean rail power-cycle.  The extra SetPower(false) drives
  //    enabled_count_ to 0 (clamped) so the GPIO actually de-asserts even if
  //    a stale ref lingered; SetPower(true) re-powers + waits PGOOD, and the
  //    USB host re-enumerates the freshly-booted TPU asynchronously.  Also
  //    clears the W24-T9 desync latch.
  sentai_tpu_rail_power_cycle();

  // 3. Re-open + rebuild interpreter + re-upload model (OpenDevice retry loop
  //    inside sentai_load_model covers any residual enumeration latency).
  g_sentai_tpu_in_recover = 1;
  int rc = sentai_load_model(g_current_model_path);
  g_sentai_tpu_in_recover = 0;
  if (rc == 0) {
    printf("TPU recover: OK — invokes restored without reflash\r\n");
    // W24-T7: a give-up reported the TPU missing (LED code 5); a successful
    // recover is the probe result that clears it.
    sentai_health_periph(PERIPH_TPU, 1);
  } else {
    printf("TPU recover: FAILED (rc=%d) — TPU may need a board power-cycle\r\n", rc);
  }
  return rc;
}

// W24-T7: in-pipeline variant for InferTask's auto-recovery.  Same sequence
// as sentai_tpu_recover(); the only difference is the reload guard bypass.
extern "C" int sentai_tpu_recover_in_pipeline(void) {
  g_sentai_tpu_reload_from_pipeline = 1;
  int rc = sentai_tpu_recover();
  g_sentai_tpu_reload_from_pipeline = 0;
  return rc;
}

// ---- sentai_load_image ----

struct SentaiJpegErrorMgr {
  struct jpeg_error_mgr pub;
  jmp_buf setjmp_buffer;
  char last_msg[JMSG_LENGTH_MAX];
};

static void sentai_jpeg_error_exit(j_common_ptr cinfo) {
  auto* myerr = reinterpret_cast<SentaiJpegErrorMgr*>(cinfo->err);
  if (cinfo->err && cinfo->err->format_message) {
    (*cinfo->err->format_message)(cinfo, myerr->last_msg);
  } else {
    myerr->last_msg[0] = '\0';
  }
  longjmp(myerr->setjmp_buffer, 1);
}

static void sentai_jpeg_output_message(j_common_ptr cinfo) {
  char buf[JMSG_LENGTH_MAX];
  (*cinfo->err->format_message)(cinfo, buf);
  printf("[jpeg] %s\r\n", buf);
}

static bool path_has_jpeg_ext(const char* path) {
  if (!path) return false;
  const char* dot = strrchr(path, '.');
  if (!dot) return false;
  auto eq_ci = [](const char* a, const char* b) {
    while (*a && *b) {
      if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
      ++a; ++b;
    }
    return (*a == '\0' && *b == '\0');
  };
  return eq_ci(dot, ".jpg") || eq_ci(dot, ".jpeg");
}

// Pure-C/POD JPEG decode helper so setjmp/longjmp never unwinds C++ objects
// with non-trivial destructors (TPU-C1).
static int decode_jpeg_to_tensor(const uint8_t* jpg_data, size_t jpg_size,
                                 uint8_t* tensor_buf,
                                 int tensor_w, int tensor_h,
                                 int tensor_c, int tensor_bytes) {
  struct jpeg_decompress_struct cinfo;
  SentaiJpegErrorMgr jerr;
  uint8_t* volatile scanline_buf = nullptr;

  memset(&cinfo, 0, sizeof(cinfo));
  memset(&jerr, 0, sizeof(jerr));
  cinfo.err = jpeg_std_error(&jerr.pub);
  jerr.pub.error_exit = sentai_jpeg_error_exit;
  jerr.pub.output_message = sentai_jpeg_output_message;

  if (setjmp(jerr.setjmp_buffer)) {
    printf("ERROR: JPEG decode failed: %s\r\n",
           jerr.last_msg[0] ? jerr.last_msg : "corrupt stream");
    jpeg_destroy_decompress(&cinfo);
    if (scanline_buf) {
      vPortFree(scanline_buf);
      scanline_buf = nullptr;
    }
    return -4;
  }

  jpeg_create_decompress(&cinfo);
  jpeg_mem_src(&cinfo, const_cast<unsigned char*>(jpg_data),
               (unsigned long)jpg_size);

  if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK) {
    jpeg_destroy_decompress(&cinfo);
    printf("ERROR: Invalid JPEG header\r\n");
    return -4;
  }

  cinfo.out_color_space = JCS_RGB;
  jpeg_start_decompress(&cinfo);

  const int img_w = (int)cinfo.output_width;
  const int img_h = (int)cinfo.output_height;
  const int img_c = (int)cinfo.output_components;
  if (img_w <= 0 || img_h <= 0 || img_c <= 0 || img_w > 4096 || img_c > 4) {
    jpeg_destroy_decompress(&cinfo);
    printf("ERROR: Unsupported JPEG geometry %dx%d ch=%d\r\n",
           img_w, img_h, img_c);
    return -4;
  }
  const size_t row_stride = (size_t)img_w * (size_t)img_c;
  scanline_buf = reinterpret_cast<uint8_t*>(pvPortMalloc(row_stride));
  if (!scanline_buf) {
    jpeg_destroy_decompress(&cinfo);
    printf("ERROR: JPEG scanline OOM (%lu bytes)\r\n", (unsigned long)row_stride);
    return -5;
  }

  printf("JPEG: %dx%d ch=%d -> tensor %dx%dx%d\r\n",
         img_w, img_h, img_c, tensor_w, tensor_h, tensor_c);

  const int copy_w = (img_w < tensor_w) ? img_w : tensor_w;
  const int copy_c = (img_c < tensor_c) ? img_c : tensor_c;
  const size_t copy_bytes = (size_t)copy_w * (size_t)copy_c;

  memset(tensor_buf, 0, (size_t)tensor_bytes);

  int row = 0;
  while (cinfo.output_scanline < cinfo.output_height) {
    JSAMPROW row_ptr = scanline_buf;
    jpeg_read_scanlines(&cinfo, &row_ptr, 1);
    if (row < tensor_h) {
      memcpy(tensor_buf + (size_t)row * (size_t)tensor_w * (size_t)tensor_c,
             scanline_buf, copy_bytes);
      row++;
    }
  }

  jpeg_finish_decompress(&cinfo);
  jpeg_destroy_decompress(&cinfo);
  vPortFree(scanline_buf);
  scanline_buf = nullptr;
  return 0;
}

extern "C" int sentai_load_image(const char* path) {
  if (sentai_detection_is_running()) {
    printf("ERROR: stop detection pipeline before loading an image\r\n");
    return -10;
  }
  if (!path || path[0] == '\0') return -3;
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;

  auto* input = coralmicro::g_interpreter->input_tensor(0);
  if (!input || !input->dims || input->dims->size < 4) return -2;

  const int tensor_h = input->dims->data[1];
  const int tensor_w = input->dims->data[2];
  const int tensor_c = input->dims->data[3];
  if (tensor_h <= 0 || tensor_w <= 0 || tensor_c <= 0) return -2;
  const int tensor_bytes = tensor_h * tensor_w * tensor_c;
  if (tensor_bytes <= 0 || (size_t)tensor_bytes > input->bytes) return -2;
  uint8_t* tensor_buf = tflite::GetTensorData<uint8_t>(input);
  if (!tensor_buf) return -2;

  std::vector<uint8_t> file_data;
  if (!coralmicro::LfsUserReadFile(path, &file_data)) {
    printf("ERROR: Failed to read %s\r\n", path);
    return -3;
  }

  const bool is_jpeg =
      (file_data.size() >= 3 &&
       file_data[0] == 0xFF &&
       file_data[1] == 0xD8 &&
       file_data[2] == 0xFF) ||
      path_has_jpeg_ext(path);

  if (is_jpeg) {
    if (file_data.empty()) {
      printf("ERROR: Empty JPEG file %s\r\n", path);
      return -4;
    }
    int rc = decode_jpeg_to_tensor(file_data.data(), file_data.size(),
                                   tensor_buf, tensor_w, tensor_h,
                                   tensor_c, tensor_bytes);
    if (rc != 0) return rc;
  } else {
    int raw_size = (int)file_data.size();
    printf("Raw image: %d bytes -> tensor %d bytes\r\n", raw_size, tensor_bytes);

    if (raw_size >= tensor_bytes) {
      memcpy(tensor_buf, file_data.data(), (size_t)tensor_bytes);
    } else {
      memset(tensor_buf, 0, (size_t)tensor_bytes);
      if (raw_size > 0) {
        memcpy(tensor_buf, file_data.data(), (size_t)raw_size);
      }
    }
  }

  if (input->type == kTfLiteInt8) {
    sentai_quant_uint8_to_int8(tensor_buf, tensor_bytes,
                               input->params.zero_point);
  }

  return 0;
}

// ---- sentai_save_output ----

// Static streaming chunk buffer in SDRAM BSS (avoids unbounded std::string
// growth on FreeRTOS heap, TPU-C1).
__attribute__((section(".sdram_bss")))
static char s_save_csv_chunk[4096];

static constexpr size_t kMaxSaveCsvBytes = 4u * 1024u * 1024u;

struct CsvStreamWriter {
  const char* path;
  size_t pos;
  size_t total_written;
  bool first_flush;
  bool truncated;
  bool io_error;

  bool flush() {
    if (io_error) return false;
    if (pos == 0 && !first_flush) return true;
    int rc = first_flush
        ? FxUserWriteFile(path, reinterpret_cast<const uint8_t*>(s_save_csv_chunk), pos)
        : FxUserAppendFile(path, reinterpret_cast<const uint8_t*>(s_save_csv_chunk), pos);
    if (rc != 1) {
      io_error = true;
      return false;
    }
    total_written += pos;
    pos = 0;
    first_flush = false;
    return true;
  }

  bool append(const char* s, size_t n) {
    if (io_error || truncated) return false;
    if (total_written + pos + n > kMaxSaveCsvBytes) {
      truncated = true;
      return false;
    }
    while (n > 0) {
      size_t avail = sizeof(s_save_csv_chunk) - pos;
      if (avail == 0) {
        if (!flush()) return false;
        avail = sizeof(s_save_csv_chunk);
      }
      size_t take = (n < avail) ? n : avail;
      memcpy(s_save_csv_chunk + pos, s, take);
      pos += take;
      s += take;
      n -= take;
    }
    return true;
  }

  bool append_cstr(const char* s) { return append(s, strlen(s)); }
  bool append_char(char c) { return append(&c, 1); }
};

extern "C" int sentai_save_output(const char* path) {
  if (sentai_detection_is_running()) {
    printf("ERROR: stop detection pipeline before saving output\r\n");
    return -10;
  }
  if (!path || path[0] == '\0') return -3;
  if (!coralmicro::g_tpu_ready || !coralmicro::g_interpreter) return -1;

  int num_out = (int)coralmicro::g_interpreter->outputs().size();
  if (num_out == 0) return -2;

  CsvStreamWriter w = {path, 0, 0, true, false, false};
  char tmp[48];

  for (int oi = 0; oi < num_out && !w.io_error && !w.truncated; oi++) {
    auto* t = coralmicro::g_interpreter->output_tensor(oi);
    if (!t || !t->dims || !t->data.data) continue;

    int n = snprintf(tmp, sizeof(tmp), "# output %d, type=%d, dims=", oi, (int)t->type);
    if (n > 0) w.append(tmp, (size_t)n < sizeof(tmp) ? (size_t)n : sizeof(tmp) - 1);
    for (int d = 0; d < t->dims->size; d++) {
      if (d > 0) w.append_char('x');
      n = snprintf(tmp, sizeof(tmp), "%d", t->dims->data[d]);
      if (n > 0) w.append(tmp, (size_t)n < sizeof(tmp) ? (size_t)n : sizeof(tmp) - 1);
    }
    w.append_char('\n');

    int total = 1;
    bool dims_valid = (t->dims->size > 0);
    for (int d = 0; d < t->dims->size; d++) {
      int dim = t->dims->data[d];
      if (dim <= 0 || total > (1024 * 1024 * 16) / dim) {
        dims_valid = false;
        break;
      }
      total *= dim;
    }
    if (!dims_valid || total <= 0) continue;

    int cols = (t->dims->size >= 2) ? t->dims->data[t->dims->size - 1] : total;
    if (cols <= 0) continue;  // guard against division by zero (TPU-C1)
    int rows = total / cols;

    for (int r = 0; r < rows && !w.io_error && !w.truncated; r++) {
      for (int c = 0; c < cols && !w.io_error && !w.truncated; c++) {
        int flat = r * cols + c;
        if (c > 0) w.append_char(',');

        switch (t->type) {
          case kTfLiteFloat32: {
            float v = ((const float*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%.6f", (double)v);
            break;
          }
          case kTfLiteInt8: {
            int8_t v = ((const int8_t*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%d", (int)v);
            break;
          }
          case kTfLiteUInt8: {
            uint8_t v = ((const uint8_t*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%u", (unsigned)v);
            break;
          }
          case kTfLiteInt32: {
            int32_t v = ((const int32_t*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%ld", (long)v);
            break;
          }
          case kTfLiteInt16: {
            int16_t v = ((const int16_t*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%d", (int)v);
            break;
          }
          default: {
            uint8_t v = ((const uint8_t*)t->data.data)[flat];
            n = snprintf(tmp, sizeof(tmp), "%u", (unsigned)v);
            break;
          }
        }
        if (n > 0) w.append(tmp, (size_t)n < sizeof(tmp) ? (size_t)n : sizeof(tmp) - 1);
      }
      w.append_char('\n');
    }
  }

  if (!w.flush() || w.io_error) {
    printf("ERROR: Failed to write %s\r\n", path);
    return -3;
  }
  if (w.truncated) {
    printf("WARNING: Output CSV truncated at %lu bytes (%s)\r\n",
           (unsigned long)w.total_written, path);
  }
  printf("Saved %d outputs to %s (%lu bytes)\r\n", num_out, path,
         (unsigned long)w.total_written);
  return 0;
}

// ============================================================================
// Multi-slot extension (Phase 1, 2026-04-28).
// Slot 0 is the legacy single-slot path — sentai_load_model(path) above.
// Slots 1..N-1 use heap-allocated arenas to avoid disturbing the
// .sdram_bss layout that FileX/LevelX state depends on.
// ============================================================================

extern "C" int sentai_load_model_slot(int slot, const char* path) {
  if (slot < 0 || slot >= coralmicro::kNumTpuSlots) {
    SERR_LOG(SERR_TPU_SLOT_OOB, (uint32_t)slot);
    return -11;
  }

  // Pipeline guard for ALL slots (Phase 2a hardening, 2026-04-29).
  // Once `pipeline.set_slot_for_cam(cam, slot)` binds a slot to a
  // camera, InferTask invokes that slot every frame.  A concurrent
  // load_slot would race against the InferTask hot path: between
  // `delete g_slot_interp[slot]` and the InferTask's
  // `g_slot_interp[slot]->Invoke()` is a use-after-free window even
  // with the slot_ready guard, because InferTask snapshots the
  // pointer locally before deref.  Force the caller to stop the
  // pipeline before any load.
  if (sentai_detection_is_running()) {
    printf("ERROR: stop detection pipeline before loading slot %d\r\n", slot);
    return -10;
  }

  // Slot 0 routes through the legacy load function so its code path
  // is unchanged byte-for-byte from the single-slot build.  sentai_load_model
  // now keeps g_slot_interp[0] / g_slot_model_data[0] / g_slot_ready[0]
  // strictly synchronized on both success and failure (TPU-C1).
  if (slot == 0) {
    return sentai_load_model(path);
  }

  // OP-S10-W27: idempotent no-op if slot already holds this exact model.
  if (coralmicro::g_slot_ready[slot] && coralmicro::g_slot_interp[slot] &&
      !g_sentai_tpu_desync_pending &&
      path && path[0] != '\0' && strcmp(path, g_slot_model_path[slot]) == 0) {
    return 0;
  }
  g_slot_model_path[slot][0] = '\0';

  // Slot N (N >= 1): heap-allocate the arena on first use, then run a
  // fresh load that uses g_slot_* state instead of the legacy globals.
  // Tear-down order matters: clear ready FIRST, then null the
  // pointer with a memory barrier, then delete.  Any reader between
  // the steps sees either ready=false (rejects via slot_ready check)
  // or interp=nullptr (rejects via second leg of the && check) — but
  // never a dangling/freed pointer.
  if (coralmicro::g_slot_interp[slot]) {
    coralmicro::g_slot_ready[slot] = false;
    auto* old_interp = coralmicro::g_slot_interp[slot];
    coralmicro::g_slot_interp[slot] = nullptr;
    __sync_synchronize();   // ensure both stores visible before delete
    delete old_interp;
  }
  if (coralmicro::g_slot_model_data[slot]) {
    auto* old_data = coralmicro::g_slot_model_data[slot];
    coralmicro::g_slot_model_data[slot] = nullptr;
    __sync_synchronize();
    // W24-T6: same per-model package teardown as slot 0 (see sentai_load_model).
    coralmicro::EdgeTpuManager::GetSingleton()->UnregisterPackagesInRange(
        old_data->data(), old_data->size());
    sentai_tpu_desc_cache_invalidate();
    delete old_data;
  }
  if (!coralmicro::g_slot_arena[slot]) {
    // Lazy alloc, 32-byte aligned via malloc + manual round-up
    // (newlib_nano lacks aligned_alloc/posix_memalign).  The 32-byte
    // alignment matches the legacy static buffer so the input tensor
    // lands on an eDMA burst boundary.  We don't track the raw
    // pointer because slot arenas are kept for the lifetime of the
    // boot — never freed.
    uint8_t* raw = (uint8_t*)malloc(coralmicro::kSlotArenaSize + 32);
    if (!raw) {
      SERR_LOG(SERR_TPU_SLOT_ALLOC, (uint32_t)slot);
      printf("ERROR: slot %d arena malloc failed\r\n", slot);
      return -5;
    }
    uint8_t* aligned = (uint8_t*)(((uintptr_t)raw + 31) & ~(uintptr_t)31);
    coralmicro::g_slot_arena[slot] = aligned;
    printf("Slot %d arena heap-allocated at %p (raw=%p, %d KB)\r\n",
           slot, aligned, raw, coralmicro::kSlotArenaSize / 1024);
  }

  if (!coralmicro::g_tpu_context) {
    printf("ERROR: EdgeTPU not ready (load slot 0 first to open the device)\r\n");
    return -1;
  }

  // newlib_nano builds without exceptions: `new` returns nullptr on
  // OOM rather than throwing.  Check before any deref to avoid the
  // null-deref class of bug.
  coralmicro::g_slot_model_data[slot] = new(std::nothrow) std::vector<uint8_t>();
  if (!coralmicro::g_slot_model_data[slot]) {
    SERR_LOG(SERR_TPU_SLOT_VEC, (uint32_t)slot);
    return -6;
  }
  if (!coralmicro::LfsUserReadFile(path,
                                    coralmicro::g_slot_model_data[slot])) {
    SERR_LOG(SERR_TPU_MODEL_LOAD, (uint32_t)slot);
    printf("ERROR: slot %d failed to load %s\r\n", slot, path);
    delete coralmicro::g_slot_model_data[slot];
    coralmicro::g_slot_model_data[slot] = nullptr;
    return -2;
  }
  printf("Slot %d model loaded: %lu bytes\r\n", slot,
         (unsigned long)coralmicro::g_slot_model_data[slot]->size());

  // Re-use the same MicroErrorReporter + resolver as the legacy path
  // (file-scope statics).  Both are stateless after init, so sharing
  // is safe across slots.  Resolver init is guarded by a static bool.
  static tflite::MicroErrorReporter slot_error_reporter;
  static tflite::MicroMutableOpResolver<7> slot_resolver;
  static bool slot_resolver_init = false;
  if (!slot_resolver_init) {
    slot_resolver.AddCustom(coralmicro::kCustomOp,
                            coralmicro::RegisterCustomOp());
    slot_resolver.AddTranspose();
    slot_resolver.AddReshape();
    slot_resolver.AddConcatenation();
    slot_resolver.AddLogistic();
    slot_resolver.AddQuantize();
    slot_resolver.AddDequantize();
    slot_resolver_init = true;
  }

  coralmicro::g_slot_interp[slot] = new(std::nothrow) tflite::MicroInterpreter(
      tflite::GetModel(coralmicro::g_slot_model_data[slot]->data()),
      slot_resolver, coralmicro::g_slot_arena[slot],
      coralmicro::kSlotArenaSize, &slot_error_reporter);
  if (!coralmicro::g_slot_interp[slot]) {
    SERR_LOG(SERR_TPU_SLOT_INTERP, (uint32_t)slot);
    delete coralmicro::g_slot_model_data[slot];
    coralmicro::g_slot_model_data[slot] = nullptr;
    return -7;
  }

  if (coralmicro::g_slot_interp[slot]->AllocateTensors() != kTfLiteOk) {
    SERR_LOG(SERR_TPU_ALLOC_TENSORS, (uint32_t)slot);
    printf("ERROR: slot %d AllocateTensors() failed\r\n", slot);
    delete coralmicro::g_slot_interp[slot];
    coralmicro::g_slot_interp[slot] = nullptr;
    return -3;
  }

  if (coralmicro::g_slot_interp[slot]->inputs().size() != 1) {
    printf("ERROR: slot %d model must have exactly one input tensor\r\n", slot);
    delete coralmicro::g_slot_interp[slot];
    coralmicro::g_slot_interp[slot] = nullptr;
    return -4;
  }

  printf("Slot %d arena used: %lu / %d KB\r\n", slot,
         (unsigned long)(coralmicro::g_slot_interp[slot]->arena_used_bytes()
                         / 1024),
         coralmicro::kSlotArenaSize / 1024);

  if (path) {
    strncpy(g_slot_model_path[slot], path, sizeof(g_slot_model_path[slot]) - 1);
    g_slot_model_path[slot][sizeof(g_slot_model_path[slot]) - 1] = '\0';
  }
  coralmicro::g_slot_ready[slot] = true;
  return 0;
}
