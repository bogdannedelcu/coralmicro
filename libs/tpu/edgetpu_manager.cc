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

#include "libs/tpu/edgetpu_manager.h"

#include <cstdio>

#include "libs/base/check.h"
#include "libs/base/mutex.h"
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
#include "libs/tpu/edgetpu_task.h"
#include "third_party/flatbuffers/include/flatbuffers/flatbuffers.h"
#include "third_party/flatbuffers/include/flatbuffers/flexbuffers.h"
#include "third_party/nxp/rt1176-sdk/components/osa/fsl_os_abstraction.h"
#else
#include "third_party/flatbuffers/include/flatbuffers/flatbuffers.h"
#include "third_party/flatbuffers/include/flatbuffers/flexbuffers.h"
#endif

namespace coralmicro {
namespace {
constexpr char kKeyVersion[] = "1";
constexpr char kKeyChipName[] = "2";
constexpr char kKeyParamCache_DEPRECATED[] = "3";
constexpr char kKeyExecutable[] = "4";

#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
constexpr TickType_t kManagerMutexTimeoutTicks = pdMS_TO_TICKS(5000);

class BoundedMutexLock {
 public:
  BoundedMutexLock(SemaphoreHandle_t mu, TickType_t ticks)
      : mu_(mu),
        locked_(mu != nullptr && xSemaphoreTake(mu, ticks) == pdTRUE) {}
  ~BoundedMutexLock() {
    if (locked_) {
      (void)xSemaphoreGive(mu_);
    }
  }
  BoundedMutexLock(const BoundedMutexLock&) = delete;
  BoundedMutexLock& operator=(const BoundedMutexLock&) = delete;
  bool locked() const { return locked_; }

 private:
  SemaphoreHandle_t mu_;
  bool locked_;
};
#endif
}  // namespace

}  // namespace coralmicro (reopened below)

// EXP-s279 TPU bring-up profiling: SRTC ticks (1/32768 s) at each stage, read from the host through
// the symbol address.  0 OpenDevice entered, 1 rail on + reset released, 2 DFU device attached,
// 3 firmware download finished, 4 read-back verify finished, 5 DFU complete, 6 runtime device
// attached, 7 USB instance published, 8 OpenDevice saw the instance, 9 driver initialised.
// 10 / 11 / 12: host port (USB_OTG2 PORTSC1.CCS) first connect, disconnect after the DFU detach,
// second connect -- sampled every 2 ms in the OpenDevice wait loop, so the device's own boot time can
// be told apart from the host stack's debounce and enumeration.
extern "C" {
uint32_t g_tpu_boot_ticks[13];
void sentai_tpu_boot_tick(int i) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  if (i >= 0 && i < 13) g_tpu_boot_ticks[i] = SNVS->LPSRTCLR;
#else
  (void)i;
#endif
}
}

namespace coralmicro {

EdgeTpuContext::EdgeTpuContext() {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  EdgeTpuTask::GetSingleton()->SetPower(true);
#endif
}

EdgeTpuContext::~EdgeTpuContext() {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  EdgeTpuTask::GetSingleton()->SetPower(false);
  // Small delay ensuring usb instance is released.
  vTaskDelay(pdMS_TO_TICKS(30));
#endif
}

EdgeTpuManager::EdgeTpuManager() : mutex_(xSemaphoreCreateMutex()) {
#if defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  if (!mutex_) {
    printf("EdgeTpuManager mutex allocation failed.\r\n");
  }
#else
  CHECK(mutex_);
#endif
}

void EdgeTpuManager::NotifyConnected(
    usb_host_edgetpu_instance_t* usb_instance) {
  __atomic_store_n(&usb_instance_, usb_instance, __ATOMIC_RELEASE);
  if (usb_instance) {
    sentai_tpu_boot_tick(7);
  } else {
    // The EdgeTPU has left the USB bus -- clean up state.
    tpu_driver_.InvalidateUsbInstance();
    current_parameter_caching_token_ = 0;
  }
}

void EdgeTpuManager::NotifyDetached() {
  __atomic_store_n(&usb_instance_, nullptr, __ATOMIC_RELEASE);
  tpu_driver_.InvalidateUsbInstance();
  current_parameter_caching_token_ = 0;
}

void EdgeTpuManager::NotifyError() { usb_error_ = true; }

// W24-T7 diagnosability: OpenDevice gave up waiting for the USB instance.
extern "C" {
volatile uint32_t g_sentai_tpu_open_timeouts = 0;
}

std::shared_ptr<EdgeTpuContext> EdgeTpuManager::OpenDevice(
    PerformanceMode mode) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  BoundedMutexLock lock(mutex_, kManagerMutexTimeoutTicks);
  if (!lock.locked()) {
    printf("%s: mutex timeout\r\n", __func__);
    return nullptr;
  }
#endif

  auto context = context_.lock();
  if (context) return context;

  printf("[EdgeTPU mgr] creating context\r\n");
  sentai_tpu_boot_tick(0);
  context = std::make_shared<EdgeTpuContext>();
  sentai_tpu_boot_tick(1);

  // W24-T7 (2026-10-31): BOUNDED wait for the USB instance.  This loop used
  // to spin until enumeration completed; when the Edge TPU did not come back
  // after a power-cycle (observed under a URB-timeout fault during DFU) the
  // caller hung here forever HOLDING mutex_, which then blocked every other
  // tpu.* call (REPL tpu.recover() dead, pipeline stuck in auto-recover).
  // 3 s is 10x a normal re-enumeration + DFU; the loader retries a bounded
  // number of times on nullptr (sentai_load_model).
  // Polled every 2 ms: with the old 100 ms step the TPU sat ready for 102 ms before this loop
  // noticed (EXP-s279, tpu_timeline build 1826).
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  int port_phase = 0;   // 0 waiting for the first connect, 1 connected (DFU), 2 disconnected, 3 reconnected
#endif
  usb_host_edgetpu_instance_t* inst = nullptr;
  for (int waited_ms = 0;
       (inst = __atomic_load_n(&usb_instance_, __ATOMIC_ACQUIRE)) == nullptr;
       waited_ms += 2) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
    {
      const bool connected = (USB_OTG2->PORTSC1 & USBHS_PORTSC1_CCS_MASK) != 0u;
      if (port_phase == 0 && connected)       { sentai_tpu_boot_tick(10); port_phase = 1; }
      else if (port_phase == 1 && !connected) { sentai_tpu_boot_tick(11); port_phase = 2; }
      else if (port_phase == 2 && connected)  { sentai_tpu_boot_tick(12); port_phase = 3; }
    }
#endif
    if (usb_error_) {
      printf("%s: Error encountered while bringing up the tpu\r\n", __func__);
      usb_error_ = false;  // Reset error.
      return nullptr;
    }
    if (waited_ms >= 3000) {
      printf("%s: no Edge TPU USB instance after %d ms\r\n", __func__, waited_ms);
      g_sentai_tpu_open_timeouts++;
      return nullptr;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  sentai_tpu_boot_tick(8);
  // Got tpu usb instance, init the tpu driver.
  printf("[EdgeTPU mgr] initializing driver\r\n");
  if (!tpu_driver_.Initialize(inst, mode)) {
    printf("[EdgeTPU mgr] driver initialize failed\r\n");
    return nullptr;
  }

  sentai_tpu_boot_tick(9);
  printf("[EdgeTPU mgr] driver initialized\r\n");
  context_ = context;
  return context;
}

EdgeTpuPackage* EdgeTpuManager::RegisterPackage(const char* package_content,
                                                size_t length) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  BoundedMutexLock lock(mutex_, kManagerMutexTimeoutTicks);
  if (!lock.locked()) {
    printf("%s: mutex timeout\r\n", __func__);
    return nullptr;
  }
#endif
  auto package_ptr = (uintptr_t)package_content;

  if (packages_.find(package_ptr) != packages_.end()) {
    return packages_[package_ptr];
  }

  auto flexbuffer_map =
      flexbuffers::GetRoot((const uint8_t*)package_ptr, length).AsMap();
  auto package_binary = flexbuffer_map[kKeyExecutable].AsString();
  flatbuffers::Verifier package_verifier((const uint8_t*)package_binary.c_str(),
                                         package_binary.length());
  if (!package_verifier.VerifyBuffer<platforms::darwinn::Package>()) {
    printf("Package verification failed.\r\n");
    return nullptr;
  }

  auto* package =
      flatbuffers::GetRoot<platforms::darwinn::Package>(package_binary.c_str());
  if (flatbuffers::VectorLength(package->serialized_multi_executable()) == 0) {
    printf("No executables to register.\r\n");
    return nullptr;
  }

  auto* multi_executable =
      flatbuffers::GetRoot<platforms::darwinn::MultiExecutable>(
          package->serialized_multi_executable()->data());
  flatbuffers::Verifier multi_executable_verifier(
      package->serialized_multi_executable()->data(),
      flatbuffers::VectorLength(package->serialized_multi_executable()));
  if (!multi_executable_verifier
           .VerifyBuffer<platforms::darwinn::MultiExecutable>()) {
    printf("MultiExecutable verification failed.\r\n");
    return nullptr;
  }

  const platforms::darwinn::Executable* inference_exe = nullptr;
  const platforms::darwinn::Executable* parameter_caching_exe = nullptr;

  for (const auto* executable_serialized :
       *(multi_executable->serialized_executables())) {
    flatbuffers::Verifier verifier(
        (const uint8_t*)executable_serialized->c_str(),
        executable_serialized->size());
    if (!verifier.VerifyBuffer<platforms::darwinn::Executable>()) {
      printf("Executable verification failed.\r\n");
      return nullptr;
    }

    const auto* executable =
        flatbuffers::GetRoot<platforms::darwinn::Executable>(
            (const uint8_t*)executable_serialized->c_str());
    if (executable->type() ==
            platforms::darwinn::ExecutableType_EXECUTION_ONLY ||
        executable->type() == platforms::darwinn::ExecutableType_STAND_ALONE) {
      inference_exe = executable;
    } else if (executable->type() ==
               platforms::darwinn::ExecutableType_PARAMETER_CACHING) {
      parameter_caching_exe = executable;
    }
  }

  if (inference_exe == nullptr) {
    printf("Package does not have inference executable.\r\n");
    return nullptr;
  }

  // sentai diagnostic: print whether this package has the separate
  // PARAMETER_CACHING executable (compiled with edgetpu_compiler's
  // parameter-caching option) or only a STAND_ALONE / EXECUTION_ONLY
  // executable.  Only the two-executable form lets EdgeTpuManager::Invoke
  // skip re-uploading parameters on subsequent frames — otherwise the
  // TPU reuploads model parameters+instructions per Invoke, dominating
  // USB wire time for large models.
  {
    uint64_t tok = inference_exe->parameter_caching_token();
    printf("[EdgeTPU pkg] inference_exe type=%d  parameter_caching_exe=%s  "
           "token=0x%08lx%08lx\r\n",
           (int)inference_exe->type(),
           parameter_caching_exe ? "present" : "none",
           (unsigned long)(tok >> 32),
           (unsigned long)(tok & 0xFFFFFFFFu));
  }

  auto* edgetpu_package =
      new EdgeTpuPackage(inference_exe, parameter_caching_exe);
  packages_[package_ptr] = edgetpu_package;

  return edgetpu_package;
}

TfLiteStatus EdgeTpuManager::Invoke(EdgeTpuPackage* package,
                                    TfLiteContext* context, TfLiteNode* node) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  BoundedMutexLock lock(mutex_, kManagerMutexTimeoutTicks);
  if (!lock.locked()) {
    return kTfLiteError;
  }
  if (__atomic_load_n(&usb_instance_, __ATOMIC_ACQUIRE) == nullptr) {
    return kTfLiteError;
  }
#endif
  if (package->parameter_caching_exe()) {
    auto token = package->parameter_caching_exe()->ParameterCachingToken();
    if (token != current_parameter_caching_token_) {
      cached_packages_.fill(nullptr);
      TfLiteStatus st =
          package->parameter_caching_exe()->Invoke(tpu_driver_, context, node);
      if (st != kTfLiteOk) return st;
      current_parameter_caching_token_ = token;
      cached_packages_[0] = package;
    } else {
      for (auto& cached_package : cached_packages_) {
        if (cached_package == package) {
          break;
        } else if (cached_package == nullptr) {
          TfLiteStatus st = package->parameter_caching_exe()->Invoke(
              tpu_driver_, context, node);
          if (st != kTfLiteOk) return st;
          cached_package = package;
          break;
        }
      }
    }
  } else {
    current_parameter_caching_token_ = 0;
  }

  return package->inference_exe()->Invoke(tpu_driver_, context, node);
}

void EdgeTpuManager::UnregisterPackagesInRange(const void* model_begin,
                                               size_t model_len) {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  BoundedMutexLock lock(mutex_, kManagerMutexTimeoutTicks);
  if (!lock.locked()) {
    printf("%s: mutex timeout\r\n", __func__);
    return;
  }
#endif
  const uintptr_t lo = (uintptr_t)model_begin;
  const uintptr_t hi = lo + model_len;
  for (auto it = packages_.begin(); it != packages_.end();) {
    if (it->first >= lo && it->first < hi) {
      EdgeTpuPackage* pkg = it->second;
      for (auto& cached : cached_packages_) {
        if (cached == pkg) cached = nullptr;
      }
      delete pkg;
      it = packages_.erase(it);
      // The TPU-side parameter cache may hold this package's parameters:
      // forget the token so the next Invoke re-uploads instead of trusting
      // a stale match.
      current_parameter_caching_token_ = 0;
    } else {
      ++it;
    }
  }
}

TfLiteStatus EdgeTpuManager::PrepareScratch(EdgeTpuPackage* package,
                                            TfLiteContext* context) {
  TfLiteStatus st = package->inference_exe()->PrepareScratch(context);
  if (st != kTfLiteOk) return st;
  if (package->parameter_caching_exe()) {
    st = package->parameter_caching_exe()->PrepareScratch(context);
  }
  return st;
}

std::optional<float> EdgeTpuManager::GetTemperature() {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  BoundedMutexLock lock(mutex_, kManagerMutexTimeoutTicks);
  if (!lock.locked()) {
    return std::nullopt;
  }
#endif
  // Only attempt to read the temperature if the device has been opened.
  auto context = context_.lock();
  if (context) return tpu_driver_.GetTemperature();
  return std::nullopt;
}

void EdgeTpuManager::DumpTpuErrorCsrs() {
#if !defined(SENTAI_PLATFORM_SIM) && !defined(SENTAI_ARM_EMU_TPU_HOST_BRIDGE)
  // EXP-s286: bounded wait.  This is a REPL diagnostic; with the detection
  // pipeline running the unbounded MutexLock never got the mutex and the
  // REPL task hung for good (board alive, console dead, no watchdog).
  if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(200)) != pdTRUE) {
    printf("[tpu] csr_errors: TPU busy (pipeline running?), CSRs not read\r\n");
    return;
  }
  tpu_driver_.DumpErrorCsrs();
  (void)xSemaphoreGive(mutex_);
#else
  tpu_driver_.DumpErrorCsrs();
#endif
}

// C bridge for the MicroPython sentai.tpu.csr_errors() diagnostic.
extern "C" void sentai_tpu_csr_errors(void) {
  EdgeTpuManager::GetSingleton()->DumpTpuErrorCsrs();
}

}  // namespace coralmicro
