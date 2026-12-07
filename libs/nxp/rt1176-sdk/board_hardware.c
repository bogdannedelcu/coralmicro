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

#include "libs/nxp/rt1176-sdk/board_hardware.h"

#include <stdio.h>
#include <string.h>

#include "libs/nxp/rt1176-sdk/board.h"
#include "libs/nxp/rt1176-sdk/pin_mux.h"
#include "third_party/nxp/rt1176-sdk/components/flash/nand/flexspi/fsl_flexspi_nand_flash.h"
#include "third_party/nxp/rt1176-sdk/components/flash/nand/fsl_nand_flash.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_caam.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_enet.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_ocotp.h"
#include "third_party/nxp/rt1176-sdk/devices/MIMXRT1176/drivers/fsl_semc.h"
#include "third_party/nxp/rt1176-sdk/middleware/multicore/mcmgr/src/mcmgr.h"

#if __CORTEX_M == 7
extern uint32_t __SDRAM_ROM;
extern uint32_t __sdram_data_start__;
extern uint32_t __sdram_data_end__;
extern uint32_t __sdram_bss_start__;
extern uint32_t __sdram_bss_end__;
static caam_job_ring_interface_t caam_job_ring_0;
static caam_job_ring_interface_t caam_job_ring_1;
static caam_job_ring_interface_t caam_job_ring_2;
static caam_job_ring_interface_t caam_job_ring_3;
#endif

static nand_handle_t nand_handle;
nand_handle_t *BOARD_GetNANDHandle(void) { return &nand_handle; }
static flexspi_device_config_t s_nand_dev_cfg;
static bool s_nand_dev_cfg_valid = false;

void BOARD_ENETFlexibleConfigure(enet_config_t *config) {
  config->miiMode = kENET_RgmiiMode;
}

extern mcmgr_status_t MCMGR_EarlyInit(void) __attribute__((weak));
extern mcmgr_status_t MCMGR_Init(void) __attribute__((weak));

void SystemInitHook(void) { MCMGR_EarlyInit(); }

#if __CORTEX_M == 7
/* Copied in from SDK sample for EVK. */
bool BOARD_InitSEMC(void) {
  semc_config_t config;
  semc_sdram_config_t sdramconfig;
  uint32_t clockFrq = CLOCK_GetRootClockFreq(kCLOCK_Root_Semc);

  /* Initializes the MAC configure structure to zero. */
  memset(&config, 0, sizeof(semc_config_t));
  memset(&sdramconfig, 0, sizeof(semc_sdram_config_t));

  /* Initialize SEMC. */
  SEMC_GetDefaultConfig(&config);
  config.dqsMode = kSEMC_Loopbackdqspad; /* For more accurate timing. */
  /* EXP-s280 (2026-12-06): SEMC queue B must stay off (BMCR1 = 0).  With its
   * page-hit (WPH) or bank-rotation (WBR) weight non-zero a 32-byte D-cache
   * line in SDRAM now and then reads back with the content it had at its
   * previous write-back: every store made since is lost, a task pops a stale
   * return address and the board resets (INVSTATE / USAGE_FAULT / IBUSERR in
   * whichever task owns the line).  Measured: both the SDK typical weights
   * and the W24-T12 tuning fail, WPH or WBR alone is enough, BMCR1 = 0
   * survives, SDRAM write-through survives.  That fits the SEMC serving a
   * linefill ahead of the queued eviction write of the same line; the
   * reordering itself was not observed on the bus.  Queue A (BMCR0) keeps
   * the SDK weights.  Do not re-enable queue B for throughput.  Evidence:
   * experiments/s280_geom_occupancy_eval/README.md section 13. */
  config.queueWeight.queuebEnable = false;
  SEMC_Init(SEMC, &config);

  /* Configure SDRAM. */
  sdramconfig.csxPinMux = kSEMC_MUXCSX0;
  sdramconfig.address = 0x80000000;
  sdramconfig.memsize_kbytes = 64 * 1024; /* 64MB = 64*1024*1KBytes*/
  sdramconfig.portSize = kSEMC_PortSize16Bit;
  sdramconfig.burstLen = kSEMC_Sdram_BurstLen8;
  sdramconfig.columnAddrBitNum = kSEMC_SdramColunm_10bit;
  sdramconfig.casLatency = kSEMC_LatencyThree;
  sdramconfig.tPrecharge2Act_Ns = 18; /* tRP */
  sdramconfig.tAct2ReadWrite_Ns = 18; /* tRCD */
  sdramconfig.tRefreshRecovery_Ns =
      120; /* Use the maximum of the (Trfc , Txsr). */
  sdramconfig.tWriteRecovery_Ns = 15; /* tWR */
  sdramconfig.tCkeOff_Ns =
      42; /* The minimum cycle of SDRAM CLK off state. CKE is off in self
             refresh at a minimum period tRAS.*/
  sdramconfig.tAct2Prechage_Ns = 42; /* tRAS */
  sdramconfig.tSelfRefRecovery_Ns = 70;
  sdramconfig.tRefresh2Refresh_Ns = 60;
  sdramconfig.tAct2Act_Ns = 30; /* tRC/tRDD */
  sdramconfig.tPrescalePeriod_Ns = 160 * (1000000000 / clockFrq);
  /* Audit M2: use 32 ms/8192 rows (high-temperature >85 C SDRAM retention
   * spec) unconditionally for outdoor thermal margin (<2% bandwidth cost). */
  sdramconfig.refreshPeriod_nsPerRow = 32 * 1000000 / 8192; /* 32ms/8192 */
  sdramconfig.refreshUrgThreshold = sdramconfig.refreshPeriod_nsPerRow;
  sdramconfig.refreshBurstLen = 1;
  sdramconfig.delayChain = 2;

  // W24-T12 (2026-10-31, EXP-s258) raised the queue B weights here for 5 ms
  // on the SXGA Edge TPU transfer.  Removed by EXP-s280: any non-zero WPH or
  // WBR loses cache-line write-backs (see queuebEnable above).
  bool ok = SEMC_ConfigureSDRAM(SEMC, kSEMC_SDRAM_CS0, &sdramconfig, clockFrq) ==
            kStatus_Success;
  return ok;
}

void BOARD_InitCAAM(void) {
  caam_config_t config;
  CAAM_GetDefaultConfig(&config);
  config.jobRingInterface[0] = &caam_job_ring_0;
  config.jobRingInterface[1] = &caam_job_ring_1;
  config.jobRingInterface[2] = &caam_job_ring_2;
  config.jobRingInterface[3] = &caam_job_ring_3;
  CAAM_Init(CAAM, &config);
}
#endif  // __CORTEX_M == 7

/* EXP-s279: quad read-from-cache for the SPI NAND (third_party/nxp/rt1176-sdk/components/flash/nand/flexspi/fsl_flexspi_nand_flash.c).
 * Page 0 (the boot FCB, never blank) is read with the single-line command and with the quad command;
 * the quad read is kept only if both reads succeed, the data is identical and it is real data (not
 * all 0x00 / 0xFF, which floating lines would also give).  Otherwise the driver stays as upstream. */
void Nand_Flash_Set_Quad_Read(bool enable);
int g_board_nand_quad_read = 0;   /* 1 = quad read in use, 0 = single line, -1 = quad tried and rejected */
static uint8_t s_nand_probe_a[2048] __attribute__((aligned(4)));
static uint8_t s_nand_probe_b[2048] __attribute__((aligned(4)));
static int s_nand_ref_valid = 0;   /* s_nand_probe_a holds page 0, read at the boot clock on one line */
static void BOARD_NandSelectReadMode(void) {
  g_board_nand_quad_read = 0;
  s_nand_ref_valid = 0;
  Nand_Flash_Set_Quad_Read(false);
  if (Nand_Flash_Read_Page(&nand_handle, 0, s_nand_probe_a, sizeof(s_nand_probe_a)) != kStatus_Success) return;
  int real_data = 0;
  for (unsigned i = 0; i < sizeof(s_nand_probe_a); ++i)
    if (s_nand_probe_a[i] != 0x00u && s_nand_probe_a[i] != 0xFFu) { real_data = 1; break; }
  if (!real_data) return;
  s_nand_ref_valid = 1;
  Nand_Flash_Set_Quad_Read(true);
  if (Nand_Flash_Read_Page(&nand_handle, 0, s_nand_probe_b, sizeof(s_nand_probe_b)) == kStatus_Success &&
      memcmp(s_nand_probe_a, s_nand_probe_b, sizeof(s_nand_probe_a)) == 0) {
    g_board_nand_quad_read = 1;
    return;
  }
  Nand_Flash_Set_Quad_Read(false);
  g_board_nand_quad_read = -1;
}

/* OP-S10-W27-T6 / audit M1: FlexSPI1 clock for the SPI NAND.  clock_config.c leaves the root on
 * OSC_RC_48M / 2 = 24 MHz.  Use crystal-locked SYS_PLL3_OUT (480 MHz, initialized by clock_config.c
 * and never re-gated post-boot unlike SYS_PLL2_PFD2 in BOARD_USDHC1ClockConfiguration) / 10 =
 * 48.0 MHz instead of uncalibrated, gated OSC_RC_400M / 8, keeping ppm frequency stability across
 * -40 C..+85 C well inside the 60 MHz internal-loopback SDR sample-clock limit.  Same rule as the
 * read mode: the faster clock is kept only if page 0 reads back identical to the reference three
 * times in a row; otherwise the 24 MHz setting is restored. */
#define BOARD_NAND_FAST_CLOCK_MUX kCLOCK_FLEXSPI1_ClockRoot_MuxSysPll3Out
#define BOARD_NAND_FAST_CLOCK_DIV 10U
int g_board_nand_clock_hz = 0;   /* FlexSPI1 root in use; negative = fast clock tried and rejected */
static void BOARD_NandSetRootClock(flexspi_device_config_t *dev, uint8_t mux, uint8_t div) {
  clock_root_config_t root = {0};
  root.mux = mux;
  root.div = div;
  FLEXSPI_Enable(FLEXSPI1, false);
  CLOCK_SetRootClock(kCLOCK_Root_Flexspi1, &root);
  FLEXSPI_Enable(FLEXSPI1, true);
  dev->flexspiRootClk = CLOCK_GetRootClockFreq(kCLOCK_Root_Flexspi1);
  FLEXSPI_UpdateDllValue(FLEXSPI1, dev, kFLEXSPI_PortA1);
  FLEXSPI_SoftwareReset(FLEXSPI1);
}
static void BOARD_NandSelectClock(flexspi_device_config_t *dev) {
  g_board_nand_clock_hz = (int)dev->flexspiRootClk;
  if (!s_nand_ref_valid) return;                       /* nothing to compare against */
  BOARD_NandSetRootClock(dev, BOARD_NAND_FAST_CLOCK_MUX, BOARD_NAND_FAST_CLOCK_DIV);
  int ok = 1;
  for (int i = 0; i < 3 && ok; ++i) {
    ok = Nand_Flash_Read_Page(&nand_handle, 0, s_nand_probe_b, sizeof(s_nand_probe_b)) == kStatus_Success &&
         memcmp(s_nand_probe_a, s_nand_probe_b, sizeof(s_nand_probe_a)) == 0;
  }
  if (ok) {
    g_board_nand_clock_hz = (int)dev->flexspiRootClk;
    return;
  }
  BOARD_NandSetRootClock(dev, kCLOCK_FLEXSPI1_ClockRoot_MuxOscRc48MDiv2, 1U);
  g_board_nand_clock_hz = -(int)dev->flexspiRootClk;
}

void BOARD_InitNAND(void) {
  flexspi_mem_config_t mem_config = {
      .deviceConfig =
          {
              .flexspiRootClk = CLOCK_GetRootClockFreq(kCLOCK_Root_Flexspi1),
              .flashSize = 0x40000,  // 256 MB virtual (data+spare), must cover 1024 blocks × 64 pages × 4096 B
              .CSIntervalUnit = kFLEXSPI_CsIntervalUnit1SckCycle,
              .CSInterval = 2,
              .CSHoldTime = 3,
              .CSSetupTime = 3,
              .dataValidTime = 0,
              .columnspace = 12,
              .enableWordAddress = 0,
              .AWRSeqIndex = 0,
              .AWRSeqNumber = 0,
              .ARDSeqIndex = 0,
              .ARDSeqNumber = 0,
              .AHBWriteWaitUnit = kFLEXSPI_AhbWriteWaitUnit2AhbCycle,
              .AHBWriteWaitInterval = 0,
          },
      .devicePort = kFLEXSPI_PortA1,
      .dataBytesPerPage = 2048,
      .bytesInPageSpareArea = 2048,
      .pagesPerBlock = 64,
      .busyOffset = 0,
      .busyBitPolarity = 0,
      .eccStatusMask = 0x30,
      .eccFailureMask = 0x20,
  };
  nand_config_t nand_config = {
      .memControlConfig = &mem_config,
      .driverBaseAddr = FLEXSPI1,
  };
  flexspi_config_t flexspi_config;
  FLEXSPI_GetDefaultConfig(&flexspi_config);
  FLEXSPI_Init(FLEXSPI1, &flexspi_config);
  Nand_Flash_Init(&nand_config, &nand_handle);
  BOARD_NandSelectReadMode();
  BOARD_NandSelectClock(&mem_config.deviceConfig);
  s_nand_dev_cfg = mem_config.deviceConfig;
  s_nand_dev_cfg_valid = true;
}

void BOARD_NandFallbackSafe(void) {
  Nand_Flash_Set_Quad_Read(false);
  g_board_nand_quad_read = -1;
  if (s_nand_dev_cfg_valid) {
    BOARD_NandSetRootClock(&s_nand_dev_cfg,
                           kCLOCK_FLEXSPI1_ClockRoot_MuxOscRc48MDiv2, 1U);
    g_board_nand_clock_hz = -(int)s_nand_dev_cfg.flexspiRootClk;
  } else {
    FLEXSPI_SoftwareReset(FLEXSPI1);
  }
}

#if __CORTEX_M == 7
/* OP-S10-W27-T6: 64-bit aligned copy/zero for multi-MB SDRAM init regions.
 * newlib-nano memcpy/memset use byte-by-byte loops (~26 ms for .sdram_bss). */
static void board_fast_copy(void *dst, const void *src, uint32_t bytes) {
  uint8_t *d = (uint8_t *)dst;
  const uint8_t *s = (const uint8_t *)src;
  if ((((uintptr_t)d | (uintptr_t)s) & 7U) == 0U) {
    uint64_t *d64 = (uint64_t *)d;
    const uint64_t *s64 = (const uint64_t *)s;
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
    d = (uint8_t *)d64;
    s = (const uint8_t *)s64;
  } else if ((((uintptr_t)d | (uintptr_t)s) & 3U) == 0U) {
    uint32_t *d32 = (uint32_t *)d;
    const uint32_t *s32 = (const uint32_t *)s;
    while (bytes >= 4U) {
      *d32++ = *s32++;
      bytes -= 4U;
    }
    d = (uint8_t *)d32;
    s = (const uint8_t *)s32;
  }
  while (bytes--) {
    *d++ = *s++;
  }
}

static void board_fast_zero(void *dst, uint32_t bytes) {
  uint8_t *d = (uint8_t *)dst;
  while (bytes && (((uintptr_t)d & 7U) != 0U)) {
    *d++ = 0;
    --bytes;
  }
  uint64_t *d64 = (uint64_t *)d;
  while (bytes >= 32U) {
    d64[0] = 0ULL;
    d64[1] = 0ULL;
    d64[2] = 0ULL;
    d64[3] = 0ULL;
    d64 += 4;
    bytes -= 32U;
  }
  while (bytes >= 8U) {
    *d64++ = 0ULL;
    bytes -= 8U;
  }
  d = (uint8_t *)d64;
  while (bytes--) {
    *d++ = 0;
  }
}
#endif  /* __CORTEX_M == 7 */

/* EXP-s279 boot profiling: SRTC ticks (1/32768 s) after each step of BOARD_InitHardware.
 * 0 entry, 1 MCMGR, 2 pins, 3 clocks, 4 MPU/caches, 5 console, 6 SEMC (SDRAM), 7 .sdram_data copy,
 * 8 .sdram_bss zero, 9 CAAM, 10 NAND. */
uint32_t g_board_init_ticks[11];
#define BOARD_INIT_TICK(i) (g_board_init_ticks[(i)] = SNVS->LPSRTCLR)

void BOARD_InitHardware(bool init_console) {
  BOARD_INIT_TICK(0);
  MCMGR_Init();
  BOARD_INIT_TICK(1);
  BOARD_InitBootPins();
  BOARD_INIT_TICK(2);
  BOARD_InitBootClocks();
  BOARD_INIT_TICK(3);
  BOARD_ConfigMPU();
  BOARD_INIT_TICK(4);
  if (init_console) {
    BOARD_InitDebugConsole();
  }
  BOARD_INIT_TICK(5);
#if __CORTEX_M == 7
  /* Audit C6 (embeded.md §2.5 / §10): never dereference unmapped SDRAM after a
   * failed SEMC init.  Retry up to 3 times; if SDRAM still fails to initialize,
   * reset cleanly instead of BusFaulting inside memcpy/memset below. */
  bool semc_ok = false;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (BOARD_InitSEMC()) {
      semc_ok = true;
      break;
    }
    printf("Failed to initialize SDRAM (attempt %d/3).\r\n", attempt + 1);
    if (attempt < 2) {
      SDK_DelayAtLeastUs(10000U, SystemCoreClock);
    }
  }
  if (!semc_ok) {
    printf("FATAL: SDRAM initialization failed after 3 attempts; resetting.\r\n");
    __DSB();
    __ISB();
    NVIC_SystemReset();
  }

  BOARD_INIT_TICK(6);
  uint32_t *sdram_rom = &__SDRAM_ROM;
  uint32_t *sdram_bss = &__sdram_bss_start__;
  uint32_t *sdram_data = &__sdram_data_start__;
  uint32_t sdram_data_end = (uint32_t)(&__sdram_data_end__);
  uint32_t sdram_bss_end = (uint32_t)(&__sdram_bss_end__);
  uint32_t sdram_data_start = (uint32_t)(&__sdram_data_start__);
  uint32_t sdram_bss_start = (uint32_t)(&__sdram_bss_start__);
  uint32_t sdram_data_size = sdram_data_end - sdram_data_start;
  uint32_t sdram_bss_size = sdram_bss_end - sdram_bss_start;
  board_fast_copy(sdram_data, sdram_rom, sdram_data_size);
  BOARD_INIT_TICK(7);
  board_fast_zero(sdram_bss, sdram_bss_size);
  BOARD_INIT_TICK(8);

  BOARD_InitCAAM();
  BOARD_INIT_TICK(9);
#endif  // __CORTEX_M == 7

  BOARD_InitNAND();
  BOARD_INIT_TICK(10);
}
