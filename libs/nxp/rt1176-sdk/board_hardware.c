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

#include "third_party/modified/nxp/rt1176-sdk/board.h"
#include "third_party/modified/nxp/rt1176-sdk/pin_mux.h"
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
  sdramconfig.refreshPeriod_nsPerRow = 64 * 1000000 / 8192; /* 64ms/8192 */
  sdramconfig.refreshUrgThreshold = sdramconfig.refreshPeriod_nsPerRow;
  sdramconfig.refreshBurstLen = 1;
  sdramconfig.delayChain = 2;

  // W24-T12 (2026-10-31, EXP-s258): SDRAM arbitration weights for the
  // non-core AXI queue (CSI / PXP / USB EHCI / eDMA).  Max QoS and age
  // weight plus max page-hit weight measured -5 ms per 1.9 MB Edge TPU
  // input transfer under SXGA 30 fps camera + PXP load (81 -> 76 ms, 12.1
  // -> 12.9 fps), no change on the VGA45 path.  Bank-rotation weight (WBR)
  // and read/write-switch weight (WRWS) made it worse.  SDK typical values
  // were WQOS 5 / WAGE 8 / WPH 0x24 / WRWS 0x60 / WBR 0x40.
  bool ok = SEMC_ConfigureSDRAM(SEMC, kSEMC_SDRAM_CS0, &sdramconfig, clockFrq) ==
            kStatus_Success;
  if (ok) {
    SEMC->BMCR1 = SEMC_BMCR1_WQOS(0xFU) | SEMC_BMCR1_WAGE(0xFU) | SEMC_BMCR1_WPH(0xFFU) |
                  SEMC_BMCR1_WRWS(0x60U) | SEMC_BMCR1_WBR(0x40U);
  }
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

/* EXP-s279: quad read-from-cache for the SPI NAND (third_party/modified/.../fsl_flexspi_nand_flash.c).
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

/* OP-S10-W27-T6: FlexSPI1 clock for the SPI NAND.  clock_config.c leaves the root on OSC_RC_48M / 2 =
 * 24 MHz.  OSC_RC_400M / 8 = 50 MHz stays inside the 60 MHz limit of the internally looped-back sample
 * clock (SDR) that FLEXSPI_GetDefaultConfig selects.  Same rule as the read mode: the faster clock is
 * kept only if page 0 then reads back identical to the reference, three times in a row; otherwise the
 * 24 MHz setting is restored. */
#define BOARD_NAND_FAST_CLOCK_DIV 8U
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
  BOARD_NandSetRootClock(dev, kCLOCK_FLEXSPI1_ClockRoot_MuxOscRc400M, BOARD_NAND_FAST_CLOCK_DIV);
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
}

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
  if (!BOARD_InitSEMC()) {
    printf("Failed to initialize SDRAM.\r\n");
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
  memcpy(sdram_data, sdram_rom, sdram_data_size);
  BOARD_INIT_TICK(7);
  memset((uint8_t *)sdram_bss, 0x0, sdram_bss_size);
  BOARD_INIT_TICK(8);

  BOARD_InitCAAM();
  BOARD_INIT_TICK(9);
#endif  // __CORTEX_M == 7

  BOARD_InitNAND();
  BOARD_INIT_TICK(10);
}
