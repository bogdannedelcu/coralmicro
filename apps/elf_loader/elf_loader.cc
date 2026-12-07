// Copyright 2022 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "apps/elf_loader/elf_loader.h"

#include <elf.h>

#include <cstring>
#include <memory>
#include <new>

#include "libs/base/filesystem.h"
#include "libs/base/reset.h"
#include "libs/base/tasks.h"
#include "libs/nxp/rt1176-sdk/board_hardware.h"
#include "libs/usb/descriptors.h"
#include "libs/usb/usb_device_task.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/timers.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_soc_src.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_gpio.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_iomuxc.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_wdog.h"

extern "C" uint32_t disable_usb_timeout;
uint32_t disable_usb_timeout __attribute__((section(".noinit_rpmsg_sh_mem")));

extern "C" uint32_t vPortGetRunTimeCounterValue(void) { return 0; }

// Audit C2 (embeded.md §10): never spin in DefaultISR or FreeRTOS fault hooks
// inside the bootloader.  Reset cleanly so the next boot recovers.
extern "C" {
void HardFault_Handler(void)  { NVIC_SystemReset(); while (1) {} }
void BusFault_Handler(void)   { NVIC_SystemReset(); while (1) {} }
void UsageFault_Handler(void) { NVIC_SystemReset(); while (1) {} }
void MemManage_Handler(void)  { NVIC_SystemReset(); while (1) {} }
void vApplicationMallocFailedHook(void) { NVIC_SystemReset(); while (1) {} }
void vApplicationStackOverflowHook(TaskHandle_t, char *) {
  NVIC_SystemReset();
  while (1) {}
}
}  // extern "C"

namespace {
using coralmicro::Lfs;
void elfloader_main(void *param);

TimerHandle_t usb_timer;
uint8_t *elfloader_recv_image = nullptr;
uint32_t elfloader_recv_size = 0;
char *elfloader_recv_path = nullptr;
uint32_t elfloader_recv_path_size = 0;
uint8_t elfloader_data[64];
class_handle_t elfloader_class_handle;
ElfloaderTarget elfloader_target = ElfloaderTarget::kRam;
lfs_file_t file_handle;
bool filesystem_formatted = false;
static bool s_wdog_armed = false;
static bool s_fast_boot = false;

static constexpr uint32_t kMaxElfSizeBytes = 10U * 1024U * 1024U;
static constexpr uint32_t kMaxPathSizeBytes = 256U;

static void elf_fast_copy(void *dst, const void *src, uint32_t bytes) {
  uint8_t *d = static_cast<uint8_t *>(dst);
  const uint8_t *s = static_cast<const uint8_t *>(src);
  if ((((uintptr_t)d | (uintptr_t)s) & 7U) == 0U) {
    uint64_t *d64 = reinterpret_cast<uint64_t *>(d);
    const uint64_t *s64 = reinterpret_cast<const uint64_t *>(s);
    while (bytes >= 32U) {
      d64[0] = s64[0];
      d64[1] = s64[1];
      d64[2] = s64[2];
      d64[3] = s64[3];
      d64 += 4;
      s64 += 4;
      bytes -= 32U;
    }
    while (bytes >= 8U) {
      *d64++ = *s64++;
      bytes -= 8U;
    }
    d = reinterpret_cast<uint8_t *>(d64);
    s = reinterpret_cast<const uint8_t *>(s64);
  } else if ((((uintptr_t)d | (uintptr_t)s) & 3U) == 0U) {
    uint32_t *d32 = reinterpret_cast<uint32_t *>(d);
    const uint32_t *s32 = reinterpret_cast<const uint32_t *>(s);
    while (bytes >= 4U) {
      *d32++ = *s32++;
      bytes -= 4U;
    }
    d = reinterpret_cast<uint8_t *>(d32);
    s = reinterpret_cast<const uint8_t *>(s32);
  }
  while (bytes--) {
    *d++ = *s++;
  }
}

static bool is_valid_load_range(uint32_t paddr, uint32_t filesz) {
  const uint64_t end = static_cast<uint64_t>(paddr) + filesz;
  if (end > 0xFFFFFFFFULL || end < paddr) return false;
  // ITCM: 0x00000000..0x00040000
  if (paddr < 0x00040000U && end <= 0x00040000ULL) return true;
  // DTCM: 0x20000000..0x20040000
  if (paddr >= 0x20000000U && end <= 0x20040000ULL) return true;
  // OCRAM1 below elf_loader (loader code lives at 0x202C0000+)
  if (paddr >= 0x20240000U && end <= 0x202C0000ULL) return true;
  // SDRAM above elf_loader heap (loader heap is 0x80000000..0x80CFFFFF)
  if (paddr >= 0x80D00000U && end <= 0x84000000ULL) return true;
  return false;
}

static bool validate_elf_image(const uint8_t *img, uint32_t size) {
  if (!img || size < sizeof(Elf32_Ehdr) || size > kMaxElfSizeBytes) {
    return false;
  }
  const auto *ehdr = reinterpret_cast<const Elf32_Ehdr *>(img);
  if (ehdr->e_ident[EI_MAG0] != ELFMAG0 || ehdr->e_ident[EI_MAG1] != ELFMAG1 ||
      ehdr->e_ident[EI_MAG2] != ELFMAG2 || ehdr->e_ident[EI_MAG3] != ELFMAG3) {
    return false;
  }
  if (ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
      ehdr->e_ident[EI_DATA] != ELFDATA2LSB ||
      ehdr->e_machine != EM_ARM ||
      EF_ARM_EABI_VERSION(ehdr->e_flags) != EF_ARM_EABI_VER5 ||
      ehdr->e_phentsize != sizeof(Elf32_Phdr) ||
      ehdr->e_phnum == 0 || ehdr->e_phnum > 32) {
    return false;
  }
  const uint64_t ph_end = static_cast<uint64_t>(ehdr->e_phoff) +
                          static_cast<uint64_t>(ehdr->e_phnum) * sizeof(Elf32_Phdr);
  if (ph_end > size) {
    return false;
  }
  // Entry point must be Thumb (bit 0 set) and in ITCM or app SDRAM.
  const uint32_t entry = ehdr->e_entry;
  if ((entry & 1U) == 0U) return false;
  const uint32_t entry_addr = entry & ~1U;
  const bool entry_ok =
      (entry_addr >= 0x00000800U && entry_addr < 0x00040000U) ||
      (entry_addr >= 0x80D00000U && entry_addr < 0x84000000U);
  if (!entry_ok) return false;

  bool has_load = false;
  for (uint16_t i = 0; i < ehdr->e_phnum; ++i) {
    const auto *phdr = reinterpret_cast<const Elf32_Phdr *>(
        img + ehdr->e_phoff + sizeof(Elf32_Phdr) * i);
    if (phdr->p_type != PT_LOAD || phdr->p_filesz == 0) {
      continue;
    }
    has_load = true;
    const uint64_t src_end =
        static_cast<uint64_t>(phdr->p_offset) + phdr->p_filesz;
    if (src_end > size) {
      return false;
    }
    if (!is_valid_load_range(phdr->p_paddr, phdr->p_filesz)) {
      return false;
    }
  }
  return has_load;
}

__attribute__((noreturn)) static void jump_to_app_msp(uint32_t app_msp,
                                                      uint32_t entry_addr) {
  __asm__ volatile(
      "movs r0, #0        \n"
      "msr  control, r0   \n"
      "isb                \n"
      "msr  msp, %0       \n"
      "isb                \n"
      "bx   %1            \n"
      :
      : "r"(app_msp), "r"(entry_addr)
      : "r0", "memory");
  while (1) {}
}

void elfloader_recv(const uint8_t *buffer, uint32_t length) {
  if (!buffer || length < 1U) return;
  if (s_wdog_armed) WDOG_Refresh(WDOG1);
  ElfloaderCommand cmd = static_cast<ElfloaderCommand>(buffer[0]);
  const ElfloaderSetSize *set_size =
      reinterpret_cast<const ElfloaderSetSize *>(&buffer[1]);
  const ElfloaderBytes *bytes =
      reinterpret_cast<const ElfloaderBytes *>(&buffer[1]);
  const ElfloaderTarget *target =
      reinterpret_cast<const ElfloaderTarget *>(&buffer[1]);
  xTimerStop(usb_timer, 0);
  switch (cmd) {
    case ElfloaderCommand::kSetSize:
      if (length < sizeof(ElfloaderSetSize) + 1U) return;
      switch (elfloader_target) {
        case ElfloaderTarget::kFilesystem:
          break;
        case ElfloaderTarget::kRam:
          delete[] elfloader_recv_image;
          elfloader_recv_image = nullptr;
          elfloader_recv_size = 0;
          if (set_size->size > 0U && set_size->size <= kMaxElfSizeBytes) {
            elfloader_recv_image = new (std::nothrow) uint8_t[set_size->size];
            if (elfloader_recv_image) {
              elfloader_recv_size = set_size->size;
            }
          }
          break;
        case ElfloaderTarget::kPath:
          free(elfloader_recv_path);
          elfloader_recv_path = nullptr;
          elfloader_recv_path_size = 0;
          if (set_size->size > 0U && set_size->size <= kMaxPathSizeBytes) {
            elfloader_recv_path = static_cast<char *>(malloc(set_size->size + 1U));
            if (elfloader_recv_path) {
              memset(elfloader_recv_path, 0, set_size->size + 1U);
              elfloader_recv_path_size = set_size->size;
            }
          }
          break;
      }
      break;
    case ElfloaderCommand::kBytes:
      if (length < sizeof(ElfloaderBytes) + 1U) return;
      if (bytes->size > length - (sizeof(ElfloaderBytes) + 1U)) return;
      switch (elfloader_target) {
        case ElfloaderTarget::kRam:
          if (elfloader_recv_image &&
              static_cast<uint64_t>(bytes->offset) + bytes->size <=
                  elfloader_recv_size) {
            memcpy(elfloader_recv_image + bytes->offset,
                   &buffer[1] + sizeof(ElfloaderBytes), bytes->size);
          }
          break;
        case ElfloaderTarget::kPath:
          if (elfloader_recv_path &&
              static_cast<uint64_t>(bytes->offset) + bytes->size <=
                  elfloader_recv_path_size) {
            memcpy(elfloader_recv_path + bytes->offset,
                   &buffer[1] + sizeof(ElfloaderBytes), bytes->size);
          }
          break;
        case ElfloaderTarget::kFilesystem:
          if (coralmicro::LfsIsMounted()) {
            lfs_file_write(Lfs(), &file_handle,
                           &buffer[1] + sizeof(ElfloaderBytes), bytes->size);
          }
          break;
      }
      break;
    case ElfloaderCommand::kDone:
      switch (elfloader_target) {
        case ElfloaderTarget::kRam:
          if (elfloader_recv_image) {
            xTaskCreate(elfloader_main, "elfloader_main",
                        configMINIMAL_STACK_SIZE * 10, elfloader_recv_image,
                        coralmicro::kAppTaskPriority, nullptr);
          }
          break;
        case ElfloaderTarget::kPath: {
          // TODO(atv): This stuff can fail. We should propagate errors back to
          // the Python side if possible.
          if (coralmicro::LfsIsMounted() && elfloader_recv_path) {
            auto dir = coralmicro::LfsDirname(elfloader_recv_path);
            coralmicro::LfsMakeDirs(dir.c_str());
            lfs_file_open(Lfs(), &file_handle, elfloader_recv_path,
                          LFS_O_TRUNC | LFS_O_CREAT | LFS_O_RDWR);
          }
          free(elfloader_recv_path);
          elfloader_recv_path = nullptr;
          elfloader_recv_path_size = 0;
        } break;
        case ElfloaderTarget::kFilesystem:
          if (coralmicro::LfsIsMounted()) {
            lfs_file_close(Lfs(), &file_handle);
          }
          break;
      }
      break;
    case ElfloaderCommand::kResetToBootloader:
      coralmicro::ResetToBootloader();
      break;
    case ElfloaderCommand::kResetToFlash:
      coralmicro::ResetToFlash();
      break;
    case ElfloaderCommand::kTarget:
      if (length < sizeof(ElfloaderTarget) + 1U) return;
      elfloader_target = *target;
      break;
    case ElfloaderCommand::kFormat:
      filesystem_formatted = coralmicro::LfsInit(/*force_format=*/true);
      break;
  }
}

bool elfloader_HandleEvent(uint32_t event, void *param) {
  bool ret = true;
  usb_device_get_hid_descriptor_struct_t *get_hid_descriptor =
      static_cast<usb_device_get_hid_descriptor_struct_t *>(param);
  switch (event) {
    case kUSB_DeviceEventSetConfiguration:
      USB_DeviceHidRecv(elfloader_class_handle,
                        elfloader_hid_endpoints[kRxEndpoint].endpointAddress,
                        elfloader_data, sizeof(elfloader_data));
      break;
    case kUSB_DeviceEventGetHidReportDescriptor:
      get_hid_descriptor->buffer = elfloader_hid_report;
      get_hid_descriptor->length = elfloader_hid_report_size;
      get_hid_descriptor->interfaceNumber =
          elfloader_interfaces[0].interfaceNumber;
      break;
    default:
      ret = false;
      break;
  }
  return ret;
}

void elfloader_SetClassHandle(class_handle_t class_handle) {
  elfloader_class_handle = class_handle;
}

usb_status_t elfloader_Handler(class_handle_t class_handle, uint32_t event,
                               void *param) {
  static uint8_t s_hid_dummy[32] __attribute__((aligned(32))) = {0};
  usb_status_t ret = kStatus_USB_Success;
  usb_device_endpoint_callback_message_struct_t *message =
      static_cast<usb_device_endpoint_callback_message_struct_t *>(param);
  switch (event) {
    case kUSB_DeviceHidEventRecvResponse:
      if (message->length != USB_UNINITIALIZED_VAL_32) {
        elfloader_recv(message->buffer, message->length);
      }
      if (SCB->CCR & SCB_CCR_DC_Msk) {
        SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t *>(s_hid_dummy),
                                sizeof(s_hid_dummy));
      }
      USB_DeviceHidSend(elfloader_class_handle,
                        elfloader_hid_endpoints[kTxEndpoint].endpointAddress,
                        s_hid_dummy, 1);
      USB_DeviceHidRecv(elfloader_class_handle,
                        elfloader_hid_endpoints[kRxEndpoint].endpointAddress,
                        elfloader_data, sizeof(elfloader_data));
      break;
    case kUSB_DeviceHidEventGetReport:
      ret = kStatus_USB_InvalidRequest;
      break;
    case kUSB_DeviceHidEventSendResponse:
    case kUSB_DeviceHidEventSetIdle:
      break;
    default:
      ret = kStatus_USB_Error;
      break;
  }
  return ret;
}

usb_device_class_config_struct_t elfloader_config_data_ = {
    elfloader_Handler,
    nullptr,
    &elfloader_class_struct,
};

typedef void (*entry_point)(void);
// EXP-s279 boot profiling: SRTC ticks (1/32768 s) at loader milestones, packed into SNVS LPGPR3 as
// three 10-bit millisecond offsets from the loader start (LPGPR1): LittleFS mounted, ELF read
// started, ELF read finished.
static uint32_t s_tick_lfs = 0, s_tick_read0 = 0, s_tick_read1 = 0;
static bool s_usb_started = true;   // false on a fast boot (USB left down)

void elfloader_main(void *param) {
  ssize_t elf_size = -1;
  uint32_t img_size = 0;
  std::unique_ptr<uint8_t[]> application_elf;
  if (!param) {
    if (s_wdog_armed) WDOG_Refresh(WDOG1);
    s_tick_read0 = SNVS->LPSRTCLR;
    elf_size = coralmicro::LfsSize("/default.elf");
    if (elf_size > 0 && static_cast<uint32_t>(elf_size) <= kMaxElfSizeBytes) {
      application_elf.reset(new (std::nothrow) uint8_t[elf_size]);
      if (application_elf) {
        if (coralmicro::LfsReadFile("/default.elf", application_elf.get(),
                                    elf_size) == static_cast<size_t>(elf_size)) {
          img_size = static_cast<uint32_t>(elf_size);
        } else {
          application_elf.reset();
        }
      }
    }
    s_tick_read1 = SNVS->LPSRTCLR;
    if (s_wdog_armed) WDOG_Refresh(WDOG1);
  } else {
    application_elf.reset(reinterpret_cast<uint8_t *>(param));
    img_size = elfloader_recv_size;
  }

  // Audit C2: validate the ELF header, segment offsets, and destination RAM
  // ranges BEFORE suspending USB or touching application memory.
  if (!application_elf || !validate_elf_image(application_elf.get(), img_size)) {
    // Fast boot without USB and no valid image: the one-shot marker is already
    // cleared, so reset into the normal path with the USB recovery window.
    if (!s_usb_started) NVIC_SystemReset();
    vTaskSuspend(nullptr);
  }

  vTaskSuspend(reinterpret_cast<TaskHandle_t>(pvTimerGetTimerID(usb_timer)));

  const Elf32_Ehdr *elf_header =
      reinterpret_cast<const Elf32_Ehdr *>(application_elf.get());
  const uint32_t entry_addr = elf_header->e_entry;

  // OP-S10-W27-T6: if fast_boot raised the Edge TPU rail early in main() and
  // PGOOD is now high, release TPU reset right before jumping into the app.
  if (s_fast_boot && GPIO_PinRead(GPIO8, 26)) {
    GPIO_PinWrite(GPIO8, 24, 1);
  }

  {
    const uint32_t t0 = SNVS->LPGPR[1];
    auto ms = [t0](uint32_t t) -> uint32_t {
      if (t == 0) return 0x3FFu;
      const uint32_t v = (uint32_t)(((uint64_t)(uint32_t)(t - t0) * 1000u) >> 15);
      return v > 0x3FEu ? 0x3FEu : v;
    };
    SNVS->LPGPR[3] = (ms(s_tick_lfs) << 20) | (ms(s_tick_read0) << 10) | ms(s_tick_read1);
  }
  SNVS->LPGPR[2] = SNVS->LPSRTCLR;   // EXP-s279: SRTC tick at the jump into the application
  if (s_wdog_armed) WDOG_Refresh(WDOG1);

  // Audit C5: quiesce interrupts, SysTick, GPT2, and USB before copying over
  // ITCM/OCRAM/SDRAM and handing off to the application.
  __disable_irq();
  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;
  GPT2->CR = 0U;
  if (s_usb_started) {
    USB_OTG1->USBCMD &= ~USB_USBCMD_RS_MASK;
  }
  for (uint32_t i = 0; i < 8U; ++i) {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }
  __DSB();
  __ISB();

  for (uint16_t i = 0; i < elf_header->e_phnum; ++i) {
    const Elf32_Phdr *program_header = reinterpret_cast<const Elf32_Phdr *>(
        application_elf.get() + elf_header->e_phoff + sizeof(Elf32_Phdr) * i);
    if (program_header->p_type != PT_LOAD || program_header->p_filesz == 0) {
      continue;
    }
    elf_fast_copy(reinterpret_cast<void *>(program_header->p_paddr),
                  application_elf.get() + program_header->p_offset,
                  program_header->p_filesz);
  }

  // Audit C5: flush dirty lines from D-Cache, disable D/I-Caches so the new
  // application fetches fresh instructions from ITCM/SDRAM, set VTOR, switch
  // back from FreeRTOS PSP to MSP, and jump to Reset_Handler.
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanDCache();
    SCB_DisableDCache();
  }
  if (SCB->CCR & SCB_CCR_IC_Msk) {
    SCB_DisableICache();
  }
  __DSB();
  __ISB();

  SCB->VTOR = 0x00000800U;
  uint32_t app_msp = *reinterpret_cast<const volatile uint32_t *>(0x00000800U);
  if (app_msp < 0x20000000U || app_msp > 0x20040000U) {
    app_msp = 0x20040000U;
  }
  jump_to_app_msp(app_msp, entry_addr);
}

void usb_device_task(void *param) {
  while (true) {
    // Fast boot: USB is down and this task has nothing to do.  It must not spin: it runs above the
    // task that loads the application and would starve it (build 1822 hung exactly like that).
    if (!s_usb_started) vTaskSuspend(nullptr);
    coralmicro::UsbDeviceTask::GetSingleton()->UsbDeviceTaskFn();
    taskYIELD();
  }
}

void usb_timer_callback(TimerHandle_t timer) {
  xTaskCreate(elfloader_main, "elfloader_main", configMINIMAL_STACK_SIZE * 10,
              nullptr, coralmicro::kAppTaskPriority, nullptr);
}
}  // namespace

extern "C" int main(int argc, char **argv) {
  // Audit C4: arm WDOG1 (20 s) before BOARD_InitHardware on flash boots (both
  // normal and fast_boot); skip only in ROM SDP / flashtool sessions.  Active
  // USB HID flashing refreshes WDOG1 in elfloader_recv().
  const bool in_sdp_flashtool =
      (SRC_GetBootMode(SRC) == kSerialDownloader) ||
      (disable_usb_timeout == 0xffffffffu);
  if (!in_sdp_flashtool) {
    wdog_config_t wdog;
    WDOG_GetDefaultConfig(&wdog);
    wdog.timeoutValue = (20U * 2U) - 1U;     // register value = seconds * 2 - 1
    wdog.enableWdog = true;
    // RT1176 WCR.WDW is write-once until reset; must stay 0 so WDOG1 keeps
    // counting during tickless-idle WFI on flash boots (C-01).
    wdog.workMode.enableWait = false;
    wdog.workMode.enableStop = false;
    wdog.workMode.enableDebug = false;
    wdog.enableInterrupt = false;
    WDOG_Init(WDOG1, &wdog);
    WDOG_Refresh(WDOG1);
    s_wdog_armed = true;
  }

  BOARD_InitHardware(false);
  // EXP-s279: the SNVS LP general-purpose register 0 survives resets and the SNVS power-down.
  // Magic 0x5A79 in the top half + bit 8 = "the application came up healthy last time" (SentAI
  // sets it at boot-complete and in sentai.sys.power_off): skip the 1 s USB window below, once.
  // The bit is cleared here, so an application that dies before boot-complete gets the window back
  // on the next boot and can still be reflashed.  LPGPR1 = SRTC tick at loader start (profiling).
  CLOCK_EnableClock(kCLOCK_Snvs);
  const uint32_t wake_word = SNVS->LPGPR[0];
  // Never in a flashtool session: there the loader is started over SDP with disable_usb_timeout set
  // to 0xffffffff and USB is the only way to talk to it (build 1821 left USB down in that case and
  // the board had to be replugged).
  const bool fast_boot = (wake_word & 0xFFFF0100u) == 0x5A790100u &&
                         !in_sdp_flashtool;
  s_fast_boot = fast_boot;
  if (fast_boot) {
    SNVS->LPGPR[0] = wake_word & ~0x100u;
    // OP-S10-W27-T6: raise Edge TPU PMIC rail early on fast_boot so the TPU
    // Boot ROM cold boot (~126 ms) overlaps LittleFS mount, ELF load, and
    // BOARD_InitHardware.  Reset stays low until PGOOD is checked before jump.
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B2_14_GPIO8_IO24, 0U);  // kEdgeTpuReset
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B2_15_GPIO8_IO25, 0U);  // kEdgeTpuPmic
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B2_16_GPIO8_IO26, 0U);  // kEdgeTpuPgood
    gpio_pin_config_t out_low  = {kGPIO_DigitalOutput, 0, kGPIO_NoIntmode};
    gpio_pin_config_t out_high = {kGPIO_DigitalOutput, 1, kGPIO_NoIntmode};
    gpio_pin_config_t in_cfg   = {kGPIO_DigitalInput,  0, kGPIO_NoIntmode};
    GPIO_PinInit(GPIO8, 24, &out_low);
    GPIO_PinInit(GPIO8, 25, &out_high);
    GPIO_PinInit(GPIO8, 26, &in_cfg);
  }
  SNVS->LPGPR[1] = SNVS->LPSRTCLR;
  // SentAI board rev 2026-10 (audit F5/F17, 2026-10-31): the legacy pin_mux
  // leaves GPIO_AD_12 (SD_PWREN_B, FDN306P gate) and GPIO_AD_16 (SD1_VSELECT,
  // NX3L1T3157 S, no pull) as parallel-CSI pads while the loader runs -- for
  // minutes during a persistent flash -- so the microSD rail/IO voltage was
  // undefined and a card once stopped answering until a physical reseat.
  // Park them: card unpowered (PWREN_B = 1) and IO rail at 3.3 V (VSELECT = 0).
  // Harmless on the older revision (those pads are unused CSI lines there).
  {
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_12_GPIO_MUX3_IO11, 0U);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_16_GPIO_MUX3_IO15, 0U);
    gpio_pin_config_t off = {kGPIO_DigitalOutput, 1, kGPIO_NoIntmode};   // PWREN_B high = card off
    gpio_pin_config_t v33 = {kGPIO_DigitalOutput, 0, kGPIO_NoIntmode};   // VSELECT low = 3.3 V
    GPIO_PinInit(GPIO3, 11, &off);
    GPIO_PinInit(GPIO3, 15, &v33);
  }
  if (!coralmicro::LfsInit()) {
    // Audit C1 (embeded.md §10): system NAND mount failed after bounded retries
    // and 24 MHz single-line fallback without auto-formatting /default.elf.
    // On fast boot (no USB), the one-shot marker was already cleared above, so
    // reset into the normal path with the USB window; on normal boot / SDP,
    // keep USB HID alive so flashtool can recover or reflash.
    if (fast_boot) {
      NVIC_SystemReset();
    }
  }
  s_tick_lfs = SNVS->LPSRTCLR;

  TaskHandle_t usb_task;
  // Create a task that keeps the device from attempting to sleep.
  xTaskCreate([](void* param) { while(true) {} }, "wake task", configMINIMAL_STACK_SIZE, nullptr, 1U, nullptr);
  xTaskCreate(usb_device_task, "usb_device_task", configMINIMAL_STACK_SIZE * 10,
              nullptr, coralmicro::kUsbDeviceTaskPriority, &usb_task);
  usb_timer = xTimerCreate("usb_timer", pdMS_TO_TICKS(fast_boot ? 2 : 1000), pdFALSE, usb_task,
                           usb_timer_callback);

  // See TRM chapter 10.3.1 for boot mode choices.
  // If boot mode is *not* the serial downloader, start the boot timer.
  if (SRC_GetBootMode(SRC) != kSerialDownloader &&
      disable_usb_timeout != 0xffffffff) {
    xTimerStart(usb_timer, 0);
  }

  elfloader_hid_endpoints[0].endpointAddress =
      coralmicro::UsbDeviceTask::GetSingleton()->next_descriptor_value() |
      (USB_IN << 7);
  elfloader_hid_endpoints[1].endpointAddress =
      coralmicro::UsbDeviceTask::GetSingleton()->next_descriptor_value() |
      (USB_OUT << 7);
  elfloader_descriptor_data.in_ep.endpoint_address =
      elfloader_hid_endpoints[0].endpointAddress;
  elfloader_descriptor_data.out_ep.endpoint_address =
      elfloader_hid_endpoints[1].endpointAddress;
  elfloader_interfaces[0].interfaceNumber =
      coralmicro::UsbDeviceTask::GetSingleton()->next_interface_value();
  coralmicro::UsbDeviceTask::GetSingleton()->AddDevice(
      elfloader_config_data_, elfloader_SetClassHandle, elfloader_HandleEvent,
      &elfloader_descriptor_data, sizeof(elfloader_descriptor_data));

  // EXP-s279: on a fast boot nobody talks to the loader over USB, and bringing the device stack up
  // costs 52 ms.  The application initialises USB from scratch anyway.
  s_usb_started = !fast_boot;
  if (s_usb_started) coralmicro::UsbDeviceTask::GetSingleton()->Init();

  vTaskStartScheduler();
  return 0;
}
