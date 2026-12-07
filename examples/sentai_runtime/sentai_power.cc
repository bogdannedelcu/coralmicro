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

#include "examples/sentai_runtime/sentai_error.h"
#include "examples/sentai_runtime/sentai_sleep_state.h"
#include "libs/base/gpio.h"

// Wake sources (modsentai_hal.cc): 0 = armed.
extern "C" int sentai_power_arm_motion(int mg);
extern "C" int sentai_power_arm_tap(int count);
extern "C" int sentai_power_arm_sound(int db);
extern "C" void sentai_power_restore_pdm_clk(void);
extern "C" void sentai_power_disarm_imu(void);
extern "C" int sentai_power_motion_latched(void);
extern "C" void sentai_fs_prepare_poweroff(void);   // sentai_runtime.cc
extern "C" void sentai_safe_boot_clear(void);       // micropython_task.c
extern "C" int sentai_detection_stop(void);         // detection_task.cc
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
// Bounded: 2,000,000 polls is tens of milliseconds, a 32 kHz synchronisation takes well under 1 ms.
// Returns false if the bits never read back as written.
bool lpcr_update(uint32_t clear, uint32_t set) {
  const uint32_t want = (SNVS->LPCR & ~clear) | set;
  SNVS->LPCR = want;
  for (uint32_t i = 0; i < 2000000u; ++i) {
    if (((SNVS->LPCR ^ want) & (clear | set)) == 0u) return true;
  }
  return false;
}

// LPGPR0 lives in the 32 kHz LP domain alongside LPCR: wait (bounded) for the
// write to read back so an immediate reset or power-down cannot drop the
// one-shot fast-boot / wake-reason marker (audit M10).
bool lpgpr0_write(uint32_t val) {
  SNVS->LPGPR[0] = val;
  for (uint32_t i = 0; i < 2000000u; ++i) {
    if (SNVS->LPGPR[0] == val) return true;
  }
  return false;
}

// Bounded consecutive-identical-read of the 32 kHz LP-domain SRTC seconds
// counter (matches NXP SNVS_LP_SRTC_GetSeconds, preventing CDC bit-skew and the
// +36.4 h LPSRTCMR/LPSRTCLR rollover glitch, audit C3).  Always takes at least
// two reads; returns false if consecutive reads do not match within the bound.
constexpr uint32_t kSrtcReadMaxTries = 16u;
bool srtc_now_s_checked(uint32_t* out) {
  uint32_t prev = (SNVS->LPSRTCMR << 17) | (SNVS->LPSRTCLR >> 15);
  for (uint32_t i = 0; i < kSrtcReadMaxTries; ++i) {
    const uint32_t cur = (SNVS->LPSRTCMR << 17) | (SNVS->LPSRTCLR >> 15);
    if (cur == prev) {
      *out = cur;
      return true;
    }
    prev = cur;
  }
  *out = prev;
  return false;
}
uint32_t srtc_now_s() {
  uint32_t now = 0;
  (void)srtc_now_s_checked(&now);
  return now;
}
}  // namespace

// Called first thing in app_main: record why the board is up, then disarm (a stale LPTA_EN alarm
// would otherwise act on the running system when the SRTC reaches it).
// The LPTA flag does not survive the wake (read 0 after an alarm wake, build 1799), so an alarm
// wake is recognised by the SRTC having reached the alarm time.
extern "C" void sentai_power_boot_snapshot(void) {
  // The SRTC is the time base for wake_info(); after a loss of VBUS it is stopped (LPCR reset).
  // Result not needed: a stopped SRTC only loses the boot timing, wake_info() then reports zeros.
  if (!(SNVS->LPCR & SNVS_LPCR_SRTC_ENV_MASK)) (void)lpcr_update(0, SNVS_LPCR_SRTC_ENV_MASK);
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
  // Best effort at boot: if the disarm does not synchronise the alarm stays armed, which costs one
  // spurious wake-interrupt flag, not a reset (LPWUI only matters with the rails off).
  (void)lpcr_update(SNVS_LPCR_LPTA_EN_MASK | SNVS_LPCR_LPWUI_EN_MASK, 0);
  if ((s_boot_gpr & kMagicMask) != kMagic) return;         // normal power-up / reset
  (void)lpgpr0_write(0u);
  const uint32_t armed = s_boot_gpr & 0x07u;               // kArmRtc|kArmMotion|kArmSound
  if (armed == 0) return;                                  // only the boot-ok marker: an ordinary reset
  sentai_sleep_boot_latch(s_boot_gpr);                     // one-shot persist-on-sleep restore flag/hint
  if ((armed & kArmRtc) && now_s >= alarm_s) {
    s_reason = "rtc"; s_t_alarm = alarm_s << 15;
    SERR_LOG(SERR_SYS_WAKE, 1);
    return;
  }
  if (armed & kArmMotion) s_boot_motion = sentai_power_motion_latched();   // before imu.init() resets the part
  if (s_boot_motion == 1) s_reason = "motion";
  else if (s_boot_motion == 2) s_reason = "single_tap";
  else if (s_boot_motion == 3) s_reason = "double_tap";
  else if (s_boot_motion == 4) s_reason = "triple_tap";
  else if (armed & kArmSound) s_reason = "sound";
  else s_reason = "unknown";
  SERR_LOG(SERR_SYS_WAKE, s_boot_motion > 0 ? 2 : (s_reason[0] == 's' ? 3 : 4));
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
  // If GPR_Z_DIS does not take, skip the LPGPR0 write and the next boot simply takes
  // the normal path with the USB window: safe by construction.
  if (lpcr_update(0, SNVS_LPCR_GPR_Z_DIS_MASK)) {
    (void)lpgpr0_write(kMagic | kFastBoot);
  }
}

namespace {
// Liveness bound for a sleep that waits only on motion / sound: the board always comes back by
// itself (embeded.md s.2 bounded behaviour, s.10 never needs a hand on the plug).
constexpr uint32_t kMaxSleepS = 3600u;
// Explicit upper ceiling on caller-supplied wake_s (24 h, audit C3): refuses ms-vs-s
// mistakes or signed-negative casts (e.g. -1 -> 0xFFFFFFFF) before any teardown.
constexpr uint32_t kMaxExplicitSleepS = 86400u;
// How long the board may keep running after the power-off request before it is treated as a fault.
constexpr uint32_t kOffConfirmMs = 2000u;
constexpr uint32_t kWakeupPinMask = 1u;                    // GPIO13_IO00

// sentai_power_off() return values (also the val of SERR_SYS_PWR_ARM_FAIL, sign dropped).
enum : int { kPwrNothingArmed = -1, kPwrImu = -2, kPwrMic = -3, kPwrAlarm = -4, kPwrWakeLow = -5,
             kPwrLpcr = -6, kPwrStillOn = -7 };

// IMU wake-up engine and microphone AAD.  The two share the WAKEUP pin.  A microphone left out of
// AAD mode pulls the pin as the rails drop (build 1803 woke at once), so with motion alone it is
// parked at 95 dB.
int arm_sensors(int motion_mg, int sound_db, int tap, uint32_t* armed) {
  if (tap < 0 || tap > 3) return kPwrImu;
  if (motion_mg > 0 && tap > 0) return kPwrImu;  // pick motion OR hardware tap
  if (motion_mg > 0) {
    if (sentai_power_arm_motion(motion_mg) != 0) return kPwrImu;
    *armed |= kArmMotion;
  } else if (tap > 0) {
    if (sentai_power_arm_tap(tap) != 0) return kPwrImu;
    *armed |= kArmMotion;
  }
  if (sound_db > 0) {
    if (sentai_power_arm_sound(sound_db) != 0) return kPwrMic;
    *armed |= kArmSound;
  } else if (motion_mg > 0 || tap > 0) {
    if (sentai_power_arm_sound(95) != 0) return kPwrMic;
  }
  return 0;
}

// SRTC alarm `after_s` seconds from now, in SRTC seconds (no calendar arithmetic).  True only if
// the alarm reads back enabled, synced, in the future, and within `after_s + 2` s (audit C3).
bool arm_alarm(uint32_t after_s) {
  if (!lpcr_update(0, SNVS_LPCR_SRTC_ENV_MASK)) return false;
  if (!lpcr_update(SNVS_LPCR_LPTA_EN_MASK, 0)) return false;
  SNVS->LPSR = SNVS_LPSR_LPTA_MASK;                        // write-1-to-clear
  uint32_t now_before = 0;
  if (!srtc_now_s_checked(&now_before)) return false;
  const uint32_t target = now_before + after_s;
  if (target <= now_before) return false;                  // uint32 wraparound guard
  SNVS->LPTAR = target;
  if (!lpcr_update(0, SNVS_LPCR_LPTA_EN_MASK)) return false;
  uint32_t now_after = 0;
  if (!srtc_now_s_checked(&now_after)) return false;
  const uint32_t armed_tar = SNVS->LPTAR;
  return (SNVS->LPCR & SNVS_LPCR_LPTA_EN_MASK) != 0u &&
         armed_tar == target &&
         armed_tar > now_after &&
         (armed_tar - now_after) <= (after_s + 2u);
}

// GPIO13 is in the SNVS domain: every enabled pin interrupt is a wake source.  All are masked; the
// USER button pad is handed to the SNVS tamper function with its SNVS-domain pull-up, as the vendor
// shutdown does.  Returns the LPWUI_EN status.
bool quiesce_snvs_pins(void) {
  GPIO13->IMR = 0;
  GPIO13->ISR = 0xFFFFFFFFu;
  IOMUXC_SetPinMux(IOMUXC_GPIO_SNVS_00_DIG_SNVS_TAMPER0, 0U);
  IOMUXC_SetPinConfig(IOMUXC_GPIO_SNVS_00_DIG_SNVS_TAMPER0, 0x0CU);
  SNVS_LP_ClearExternalTamperStatus(SNVS, kSNVS_ExternalTamper1);
  return lpcr_update(0, SNVS_LPCR_LPWUI_EN_MASK);
}
}  // namespace

// Planned power-off (embeded.md s.9 decommissioning).  Order: arm and verify the wake sources,
// refuse here if anything is wrong (nothing has been torn down yet), then stop the pipeline,
// dismount the card cleanly, quiesce the SNVS pins and cut the rails.
//   wake_s    SRTC alarm in seconds (max kMaxExplicitSleepS = 24 h).  0 = wake on motion / sound
//             only; the board still wakes after kMaxSleepS (1 h) so that a quiet sensor can never
//             leave it off for good.
//   motion_mg IMU wake-up threshold, 0 = off.     sound_db  T5838 AAD-A threshold 60..95, 0 = off.
//   dry       arm, print the SNVS state and return 0 without powering off.
// Returns a negative code (and logs SERR_SYS_PWR_ARM_FAIL) when it refuses.  On success it does
// not return: either the rails drop, or - wake already pending, or the PMIC did not switch off
// within kOffConfirmMs (SERR_SYS_PWR_STILL_ON) - the chip is reset and boots as from a wake.
extern "C" int sentai_power_off(uint32_t wake_s, int motion_mg, int sound_db, int dry, int persist, int tap) {
  uint32_t armed = 0;
  const bool sound_pin_touched = (sound_db > 0 || motion_mg > 0 || tap > 0);
  int rc = arm_sensors(motion_mg, sound_db, tap, &armed);
  if (rc == 0 && wake_s == 0 && armed == 0) return kPwrNothingArmed;
  if (rc == 0) {
    if (wake_s > kMaxExplicitSleepS) {
      rc = kPwrAlarm;
    } else {
      uint32_t alarm_s = (wake_s == 0) ? kMaxSleepS : wake_s;
      if (alarm_s < 4u) alarm_s = 4u;
      if (!arm_alarm(alarm_s)) rc = kPwrAlarm; else armed |= kArmRtc;
    }
  }
  // LPGPR is held at zero while LPSR.PGD is set, and PGD returns at every power-down; GPR_Z_DIS
  // keeps the register usable (a write read back 0 without it, build 1799).
  if (rc == 0 && !lpcr_update(0, SNVS_LPCR_GPR_Z_DIS_MASK)) rc = kPwrLpcr;
  const bool pin_armed = (armed & (kArmMotion | kArmSound)) != 0u;
  if (rc == 0 && pin_armed && !(GPIO13->PSR & kWakeupPinMask)) rc = kPwrWakeLow;
  if (rc != 0) {
    // Disarm SRTC alarm and restore any already-armed sensors on refusal (Slice 1).
    (void)lpcr_update(SNVS_LPCR_LPTA_EN_MASK, 0);
    SNVS->LPSR = SNVS_LPSR_LPTA_MASK;
    if (armed & kArmMotion) sentai_power_disarm_imu();
    if (sound_pin_touched) sentai_power_restore_pdm_clk();
    SERR_LOG(SERR_SYS_PWR_ARM_FAIL, (uint32_t)(-rc));
    return rc;
  }
  if (dry) {
    if (persist) (void)sentai_sleep_save_before_poweroff(/*dry=*/1);
    printf("[POWER] dry run: LPCR 0x%08lX LPSR 0x%08lX LPTAR %lu now %lu armed 0x%lX WAKEUP pin %lu\r\n",
           (unsigned long)SNVS->LPCR, (unsigned long)SNVS->LPSR, (unsigned long)SNVS->LPTAR,
           (unsigned long)srtc_now_s(), (unsigned long)armed, (unsigned long)(GPIO13->PSR & kWakeupPinMask));
    // Always disarm LPTA_EN after a dry run so a stale SRTC alarm is not left active.
    (void)lpcr_update(SNVS_LPCR_LPTA_EN_MASK, 0);
    SNVS->LPSR = SNVS_LPSR_LPTA_MASK;
    // dry==1 restores IMU/PDMCLK cleanly; dry==2 leaves sensors armed for live WAKEUP-pin diagnostics.
    if (dry == 1) {
      if (armed & kArmMotion) sentai_power_disarm_imu();
      if (sound_pin_touched) sentai_power_restore_pdm_clk();
    }
    return 0;
  }

  // ---- point of no return: from here the function ends in a power-off or in a reset ----
  SERR_LOG(SERR_SYS_PWR_OFF, armed);
  (void)sentai_detection_stop();   // status not needed: stopped or never started, both are fine here
  // SYS-C1: a /main.py that intentionally enters power_off() never returns to
  // micropython_repl_task's post-run clear; clear /log/.boot_pending here so
  // planned sleep-wake cycles do not trip 3-strike SAFE MODE.
  sentai_safe_boot_clear();
  // OP-S10-W27: persist live peripheral config to microSD (write-on-change) BEFORE
  // dismounting the card, and pack the 12-bit fast camera hint into LPGPR0.
  const uint32_t sleep_hint = persist ? sentai_sleep_save_before_poweroff(/*dry=*/0) : 0u;
  (void)lpgpr0_write(kMagic | kFastBoot | armed | sleep_hint);
  sentai_fs_prepare_poweroff();    // FR stopped, boot log flushed, card dismounted and marked clean
  const bool pins_ok = quiesce_snvs_pins();
  vTaskDelay(pdMS_TO_TICKS(300));  // console drains, SNVS_00 pad settles
  GPIO13->ISR = 0xFFFFFFFFu;
  if (pin_armed) {
    GPIO13->ICR1 = (GPIO13->ICR1 & ~3u) | 3u;              // IO00 falling edge
    GPIO13->IMR = kWakeupPinMask;
  }
  // A wake that arrived during the teardown (GPIO13 edge or SRTC alarm expiry
  // while flushing/unmounting SD) would be missed once rails drop: treat it as
  // an immediate wake (controlled reset; the next boot reports the reason from
  // LPGPR0, audit C3 / SYS-C2).  Require >= 2 s margin before TOP so the alarm
  // cannot fire during LPCR sync + PMIC ramp-down.
  uint32_t now_before_off = 0;
  const bool srtc_ok = srtc_now_s_checked(&now_before_off);
  const uint32_t armed_tar = SNVS->LPTAR;
  const bool rtc_expired = !srtc_ok ||
                           (armed_tar <= now_before_off) ||
                           ((armed_tar - now_before_off) < 2u) ||
                           ((SNVS->LPSR & SNVS_LPSR_LPTA_MASK) != 0u);
  const bool wake_pending = rtc_expired ||
                            (pin_armed && !(GPIO13->PSR & kWakeupPinMask));
  if (pins_ok && !wake_pending) {
    SNVS->LPCR |= SNVS_LPCR_DP_EN_MASK | SNVS_LPCR_TOP_MASK;
    for (uint32_t waited = 0; waited < kOffConfirmMs; waited += 10u) vTaskDelay(pdMS_TO_TICKS(10));
    SERR_LOG(SERR_SYS_PWR_STILL_ON, SNVS->LPCR);            // the rails should be gone by now
  }
  NVIC_SystemReset();
  return kPwrStillOn;                                       // not reached
}

// OP-S10-W27-T5: the Edge TPU needs ~175 ms to boot its ROM after reset and ~590 ms more to boot the
// firmware it gets over DFU (tpu_timeline, build 1830).  SentAI opens it at every boot anyway, so the
// rail goes on as early as main() allows and that time overlaps the rest of the boot.
//   stage 0 (after GpioInit): rail on.
//   stage 1 (after the USB stacks, ~25 ms later): release reset if the rail reports power good.
// Called from main() before the scheduler: GPIO writes only, no waiting.  If PGOOD is not up yet the
// reset stays asserted and EdgeTpuTask::HandleSetPowerRequest does the sequence later, as before.
extern "C" void sentai_tpu_boot_tick(int i);   // libs/tpu/edgetpu_manager.cc
extern "C" void sentai_early_tpu_power(int stage) {
  if (stage == 0) {
    coralmicro::GpioSet(coralmicro::Gpio::kEdgeTpuPmic, true);
  } else if (coralmicro::GpioGet(coralmicro::Gpio::kEdgeTpuPgood)) {
    coralmicro::GpioSet(coralmicro::Gpio::kEdgeTpuReset, true);
    sentai_tpu_boot_tick(1);   // "rail on, reset released" of the TPU timeline
  }
}
