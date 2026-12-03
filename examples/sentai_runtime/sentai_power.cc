// EXP-s279 — SNVS deep power-down with SRTC wake (sentai.sys.power_off).
//
// Sequence of examples/camera_streaming_http shutdown_system() (SDK calls, same order).  Measured on
// board rev 1.1 (58eb) with build 1797: 0.03 W at the USB input, wake on the alarm (10 s and 19 s),
// cold boot from flash.  Does not return on success.
//
// Two things SentAI needs on top of that sequence (experiments/s279_deep_sleep_capture/README.md):
//  1. GPIO13 is in the SNVS domain.  With GPIO13 pin interrupts left enabled (SentAI: IO00 WAKEUP,
//     IO03 USER button, IO08) the board came straight back with a POR reset and the rails never
//     dropped; with GPIO13->IMR = 0 it stays off until the alarm.
//  2. libs/base must be built with ENABLE_TEMP_SENSOR=1 (TempSensorInit at boot).  With 0 the board
//     powered down but woke after 40-60 s whatever the alarm said.  Mechanism not understood.
#include "fsl_device_registers.h"
#include "fsl_iomuxc.h"
#include "fsl_snvs_lp.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cstdio>

// Wake sources (modsentai_hal.cc): 0 = armed.
extern "C" int sentai_power_arm_motion(int mg);
extern "C" int sentai_power_arm_sound(int db);
extern "C" int sentai_power_motion_latched(void);
extern "C" void sentai_fs_prepare_poweroff(void);   // sentai_runtime.cc
extern "C" void sentai_boot_stamp_at(int i, uint32_t tick);   // defined below

namespace {
// SNVS LPGPR0 survives the power-down: magic | armed sources.
constexpr uint32_t kMagic = 0x5A790000u, kMagicMask = 0xFFFF0000u;
constexpr uint32_t kArmRtc = 1u, kArmMotion = 2u, kArmSound = 4u;
constexpr uint32_t kFastBoot = 0x100u;   // one-shot: apps/elf_loader skips its 1 s USB window
// SRTC ticks (1/32768 s, low 32 bits): reference (alarm or loader start), loader start (LPGPR1) and
// jump into the app (LPGPR2), both written by the loader, app_main entry, boot complete.
uint32_t s_t_alarm = 0, s_t_loader = 0, s_t_jump = 0, s_t_app = 0, s_t_ready = 0;
uint32_t s_boot_gpr = 0, s_boot_lpsr = 0;
int s_boot_motion = -1;
const char* s_reason = "power";

// LPCR lives in the 32 kHz LP domain: a write is visible to a read only after it has synchronised.
// Two read-modify-writes in a row can therefore drop the first one (build 1800 lost LPTA_EN this
// way and never woke).  Every update goes through here and waits for the read-back.
void lpcr_update(uint32_t clear, uint32_t set) {
  const uint32_t want = (SNVS->LPCR & ~clear) | set;
  SNVS->LPCR = want;
  for (uint32_t i = 0; i < 2000000u && ((SNVS->LPCR ^ want) & (clear | set)); ++i) {}
}
uint32_t srtc_now_s() { return (SNVS->LPSRTCMR << 17) | (SNVS->LPSRTCLR >> 15); }
}  // namespace

// Called first thing in app_main: record why the board is up, then disarm (a stale LPTA_EN alarm
// would otherwise act on the running system when the SRTC reaches it).
// The LPTA flag does not survive the wake (read 0 after an alarm wake, build 1799), so an alarm
// wake is recognised by the SRTC having reached the alarm time.
extern "C" void sentai_power_boot_snapshot(void) {
  // The SRTC is the time base for wake_info(); after a loss of VBUS it is stopped (LPCR reset).
  if (!(SNVS->LPCR & SNVS_LPCR_SRTC_ENV_MASK)) lpcr_update(0, SNVS_LPCR_SRTC_ENV_MASK);
  s_t_app = SNVS->LPSRTCLR;
  s_t_loader = SNVS->LPGPR[1];
  s_t_jump = SNVS->LPGPR[2];
  {  // loader milestones packed by apps/elf_loader into LPGPR3 (ms after the loader start)
    const uint32_t w = SNVS->LPGPR[3];
    const uint32_t f[3] = {(w >> 20) & 0x3FFu, (w >> 10) & 0x3FFu, w & 0x3FFu};
    for (int i = 0; i < 3; ++i)
      if (f[i] != 0x3FFu && s_t_loader != 0) sentai_boot_stamp_at(15 + i, s_t_loader + ((f[i] << 15) / 1000u));
  }
  s_t_alarm = s_t_loader;                                  // default reference: loader start
  s_boot_gpr = SNVS->LPGPR[0];
  s_boot_lpsr = SNVS->LPSR;
  const uint32_t now_s = srtc_now_s();
  const uint32_t alarm_s = SNVS->LPTAR;
  lpcr_update(SNVS_LPCR_LPTA_EN_MASK | SNVS_LPCR_LPWUI_EN_MASK, 0);
  if ((s_boot_gpr & kMagicMask) != kMagic) return;         // normal power-up / reset
  SNVS->LPGPR[0] = 0;
  const uint32_t armed = s_boot_gpr & 0xFFu;
  if (armed == 0) return;                                  // only the boot-ok marker: an ordinary reset
  if ((armed & kArmRtc) && now_s >= alarm_s) { s_reason = "rtc"; s_t_alarm = alarm_s << 15; return; }
  if (armed & kArmMotion) s_boot_motion = sentai_power_motion_latched();   // before imu.init() resets the part
  if (s_boot_motion == 1) s_reason = "motion";
  else if (armed & kArmSound) s_reason = "sound";
  else s_reason = "unknown";
}
extern "C" const char* sentai_wake_reason(void) { return s_reason; }
// Milliseconds after the reference: [0] loader start, [1] jump into the app, [2] app_main entry,
// [3] boot complete, [4] now.  Reference = the alarm second for "rtc", the loader start otherwise.
extern "C" void sentai_wake_times_ms(int32_t out[5]) {
  const uint32_t t[5] = {s_t_loader, s_t_jump, s_t_app, s_t_ready, SNVS->LPSRTCLR};
  for (int i = 0; i < 5; ++i) out[i] = (int32_t)(((uint64_t)(uint32_t)(t[i] - s_t_alarm) * 1000u) >> 15);
}
// Boot profiling: SRTC stamp i (0..11), read back in ms by sentai.sys.boot_stamps().
namespace { uint32_t s_stamp[20] = {0}; }
extern "C" void sentai_boot_stamp(int i) { if (i >= 0 && i < 20) s_stamp[i] = SNVS->LPSRTCLR; }
extern "C" void sentai_boot_stamp_at(int i, uint32_t tick) { if (i >= 0 && i < 20) s_stamp[i] = tick; }
extern "C" int sentai_boot_stamp_ms(int i) {
  if (i < 0 || i >= 20 || s_stamp[i] == 0) return -1;
  return (int)(((uint64_t)(uint32_t)(s_stamp[i] - s_t_alarm) * 1000u) >> 15);
}
// Boot complete and healthy: stamp the time and let the loader skip its 1 s USB window next time.
extern "C" void sentai_power_mark_boot_ok(void) {
  s_t_ready = SNVS->LPSRTCLR;
  lpcr_update(0, SNVS_LPCR_GPR_Z_DIS_MASK);
  SNVS->LPGPR[0] = kMagic | kFastBoot;
}

// wake_s: SRTC alarm in seconds (0 = none).  motion_mg: IMU wake-up threshold (0 = off).
// sound_db: T5838 AAD-A threshold 60..95 dB SPL (0 = off).  Motion and sound share the WAKEUP pin
// (GPIO13_IO00, active low).  Returns <0 if a source could not be armed; no return on success.
// dry != 0: arm everything, print the SNVS state and return 0 WITHOUT powering off (the sources
// stay armed until the next boot or power_off call).
extern "C" int sentai_power_off(uint32_t wake_s, int motion_mg, int sound_db, int dry) {
  uint32_t armed = 0;
  if (motion_mg > 0) { if (sentai_power_arm_motion(motion_mg) != 0) return -2; armed |= kArmMotion; }
  if (sound_db > 0)  { if (sentai_power_arm_sound(sound_db) != 0)  return -3; armed |= kArmSound; }
  // The microphone shares the WAKEUP pin.  Left out of AAD mode it pulls the pin as the rails drop
  // and the board wakes at once (wake_motion300 run, build 1803); in AAD mode at 95 dB it stays
  // quiet (25 s off with the IMU armed).  So with motion alone the mic is parked at 95 dB.
  else if (motion_mg > 0) { if (sentai_power_arm_sound(95) != 0) return -3; }
  if (wake_s == 0 && armed == 0) return -1;                // nothing would ever wake the board

  // Ensure SRTC is running before reading its time (no SNVS_LP_Init: it may reset the SRTC).
  SNVS_LP_SRTC_StartTimer(SNVS);
  SNVS_LP_SRTC_DisableInterrupts(SNVS, kSNVS_SRTC_AlarmInterrupt);
  SNVS_LP_SRTC_ClearStatusFlags(SNVS, kSNVS_SRTC_AlarmInterruptFlag);
  if (wake_s > 0) {
    if (wake_s < 2) wake_s = 2;
    snvs_lp_srtc_datetime_t alarm_dt;
    SNVS_LP_SRTC_GetDatetime(SNVS, &alarm_dt);
    uint32_t total_s = alarm_dt.second + wake_s;
    alarm_dt.second  = total_s % 60u;
    uint32_t total_m = alarm_dt.minute + total_s / 60u;
    alarm_dt.minute  = total_m % 60u;
    uint32_t total_h = alarm_dt.hour + total_m / 60u;
    alarm_dt.hour    = static_cast<uint8_t>(total_h % 24u);
    alarm_dt.day    += static_cast<uint8_t>(total_h / 24u);
    if (SNVS_LP_SRTC_SetAlarm(SNVS, &alarm_dt) != kStatus_Success) return -4;
    SNVS_LP_SRTC_EnableInterrupts(SNVS, kSNVS_SRTC_AlarmInterrupt);
    lpcr_update(0, SNVS_LPCR_LPTA_EN_MASK);   // wait until LPTA_EN reads back before the next LPCR write
    armed |= kArmRtc;
  }
  printf("[POWER] off: rtc %lu s, motion %d mg, sound %d dB\r\n", (unsigned long)wake_s, motion_mg, sound_db);
  // LPGPR is held at zero while the power-glitch flag (LPSR.PGD) is set, and PGD comes back at every
  // power-down; GPR_Z_DIS keeps the register usable (measured: write reads back 0 without it).
  lpcr_update(0, SNVS_LPCR_GPR_Z_DIS_MASK);
  SNVS->LPGPR[0] = kMagic | kFastBoot | armed;

  // The alarm must really be armed and in the future before the rails go: a board that powers off
  // with no wake source needs a hand on the USB plug.
  const bool alarm_ok = !(armed & kArmRtc) ||
      ((SNVS->LPCR & SNVS_LPCR_LPTA_EN_MASK) && SNVS->LPTAR > srtc_now_s());
  if (dry || !alarm_ok) {
    printf("[POWER] %s: LPCR 0x%08lX LPSR 0x%08lX LPTAR %lu now %lu LPGPR0 0x%08lX WAKEUP pin %lu\r\n",
           alarm_ok ? "dry run" : "ALARM NOT ARMED, staying on", (unsigned long)SNVS->LPCR,
           (unsigned long)SNVS->LPSR, (unsigned long)SNVS->LPTAR, (unsigned long)srtc_now_s(),
           (unsigned long)SNVS->LPGPR[0], (unsigned long)(GPIO13->PSR & 1u));
    if (!alarm_ok) { SNVS->LPGPR[0] = 0; return -4; }
    return 0;
  }

  // Nothing is written after this point: boot log flushed, card dismounted and marked clean.
  sentai_fs_prepare_poweroff();

  // GPIO13 is in the SNVS domain: every enabled pin interrupt is a wake source.  Leave only what was
  // asked for: IO00 (WAKEUP, falling edge) when motion or sound is armed, nothing otherwise.
  GPIO13->IMR = 0;
  GPIO13->ISR = 0xFFFFFFFFu;
  // Then the vendor order: re-mux + clear + LPWUI_EN, 300 ms wait, TOP.
  IOMUXC_SetPinMux(IOMUXC_GPIO_SNVS_00_DIG_SNVS_TAMPER0, 0U);
  IOMUXC_SetPinConfig(IOMUXC_GPIO_SNVS_00_DIG_SNVS_TAMPER0, 0x0CU);
  SNVS_LP_ClearExternalTamperStatus(SNVS, kSNVS_ExternalTamper1);
  lpcr_update(0, SNVS_LPCR_LPWUI_EN_MASK);
  vTaskDelay(pdMS_TO_TICKS(300));  // allow log to flush (and the SNVS_00 pad to settle)
  GPIO13->ISR = 0xFFFFFFFFu;       // anything latched during the wait
  if (armed & (kArmMotion | kArmSound)) {
    if (!(GPIO13->PSR & 1u)) {     // WAKEUP already low: it would wake at once
      SNVS->LPGPR[0] = 0;
      printf("[POWER] WAKEUP pin already asserted -- not powering off\r\n");
      return -5;
    }
    GPIO13->ICR1 = (GPIO13->ICR1 & ~3u) | 3u;   // IO00 falling edge
    GPIO13->IMR = 1u;
  }
  SNVS->LPCR |= SNVS_LPCR_DP_EN_MASK | SNVS_LPCR_TOP_MASK;
  while (true) {}
  return -1;
}
